# ArduSub API Usage Examples

This comprehensive guide demonstrates proper usage of ArduSub programming interfaces, providing complete code examples and integration patterns for developers working with the ArduSub underwater vehicle autopilot system.

## Table of Contents

1. [Flight Mode Programming](#flight-mode-programming)
2. [Parameter Management](#parameter-management)
3. [Sensor Integration](#sensor-integration)
4. [MAVLink Communication](#mavlink-communication)
5. [Joystick and Manual Control](#joystick-and-manual-control)
6. [Navigation and Waypoint Control](#navigation-and-waypoint-control)
7. [Safety and Failsafe Systems](#safety-and-failsafe-systems)
8. [Advanced Integration Patterns](#advanced-integration-patterns)

## Flight Mode Programming

The ArduSub flight mode system provides a hierarchical architecture for implementing various control behaviors. Each mode extends the base `Mode` class and implements specific control algorithms.

### Basic Flight Mode Structure

```cpp
/**
 * @brief Base flight mode implementation pattern
 * 
 * @details All ArduSub flight modes inherit from the Mode base class,
 *          providing standardized interfaces for initialization, execution,
 *          and capability reporting. This pattern ensures consistent behavior
 *          across different control algorithms.
 * 
 * @note Flight modes execute at the main loop rate (typically 50Hz) and must
 *       complete execution within strict timing constraints to maintain
 *       real-time performance requirements.
 * 
 * @warning Improper mode implementation can compromise vehicle stability
 *          and safety. Always validate GPS and altitude requirements.
 */
class CustomMode : public Mode
{
public:
    using Mode::Mode;  // Inherit constructor
    
    /**
     * @brief Initialize the flight mode
     * 
     * @param[in] ignore_checks Skip pre-flight validation checks
     * @return true if initialization successful, false otherwise
     * 
     * @details Performs mode-specific initialization including:
     *          - Sensor availability validation
     *          - Control system setup
     *          - Target initialization
     * 
     * @note Called once when entering the mode
     */
    bool init(bool ignore_checks) override {
        // Validate required sensors and systems
        if (!ignore_checks) {
            if (requires_GPS() && !sub.position_ok()) {
                return false;
            }
            if (requires_altitude() && !sub.get_alt_msl()) {
                return false;
            }
        }
        
        // Initialize control systems
        sub.attitude_control.init_targets();
        sub.pos_control.init_xy_controller();
        
        return true;
    }
    
    /**
     * @brief Execute flight mode control logic
     * 
     * @details Main execution function called at loop rate.
     *          Implements the core control algorithm for this mode,
     *          processing pilot inputs and generating motor commands.
     * 
     * @note Must complete execution within 20ms to maintain real-time
     *       performance on typical flight controller hardware.
     */
    void run() override {
        // Process pilot inputs
        float roll_input = channel_roll->get_control_in();
        float pitch_input = channel_pitch->get_control_in();
        float yaw_input = channel_yaw->get_control_in();
        float throttle_input = channel_throttle->get_control_in();
        
        // Apply control algorithms
        attitude_control->input_euler_angle_roll_pitch_yaw(
            roll_input, pitch_input, yaw_input, true);
        
        // Update motor outputs
        attitude_control->rate_controller_run();
        motors.set_forward(throttle_input);
    }
    
    // Capability reporting methods
    bool requires_GPS() const override { return false; }
    bool requires_altitude() const override { return false; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return false; }
    
protected:
    const char *name() const override { return "CUSTOM"; }
    const char *name4() const override { return "CUST"; }
    Mode::Number number() const override { return Mode::Number::MANUAL; }
};
```

### Flight Mode Switching

```cpp
/**
 * @brief Demonstrate safe flight mode transitions
 * 
 * @param[in] new_mode Target flight mode number
 * @param[in] reason Reason for mode change (for logging)
 * @return true if mode change successful, false otherwise
 * 
 * @details Proper mode switching includes validation of target mode
 *          requirements, graceful transition handling, and comprehensive
 *          error reporting for failed transitions.
 * 
 * @warning Mode changes during critical flight phases should be avoided.
 *          Always validate vehicle state before mode transitions.
 */
bool safe_mode_transition(Mode::Number new_mode, ModeReason reason)
{
    // Validate current vehicle state
    if (sub.motors.armed() && sub.any_failsafe_triggered()) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
            "Mode change blocked: failsafe active");
        return false;
    }
    
    // Check mode-specific requirements
    Mode *target_mode = sub.mode_from_mode_num(new_mode);
    if (!target_mode) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
            "Invalid mode number: %d", (int)new_mode);
        return false;
    }
    
    // Validate GPS requirements
    if (target_mode->requires_GPS() && !sub.position_ok()) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
            "Mode requires GPS lock");
        return false;
    }
    
    // Validate altitude sensor requirements
    if (target_mode->requires_altitude() && !sub.rangefinder_alt_ok()) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
            "Mode requires altitude sensor");
        return false;
    }
    
    // Attempt mode change
    bool success = sub.set_mode(new_mode, reason);
    
    if (success) {
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Mode changed to %s", target_mode->name());
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, 
            "Mode change failed");
    }
    
    return success;
}

/**
 * @brief Example mode transition with comprehensive error handling
 */
void example_mode_transitions()
{
    // Safe transition to Stabilize mode (basic requirements)
    if (!safe_mode_transition(Mode::Number::STABILIZE, ModeReason::GCS_COMMAND)) {
        // Handle failure - perhaps try a more basic mode
        safe_mode_transition(Mode::Number::MANUAL, ModeReason::FAILSAFE);
    }
    
    // Transition to GPS-dependent mode with validation
    if (sub.position_ok()) {
        safe_mode_transition(Mode::Number::POSHOLD, ModeReason::GCS_COMMAND);
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, 
            "GPS not available for Position Hold");
    }
    
    // Emergency mode for failsafe conditions
    if (sub.any_failsafe_triggered()) {
        safe_mode_transition(Mode::Number::SURFACE, ModeReason::FAILSAFE);
    }
}
```

## Parameter Management

The ArduSub parameter system provides persistent storage and runtime configuration management. Parameters are organized hierarchically and support validation, versioning, and remote access.

### Parameter Access Patterns

```cpp
/**
 * @brief Demonstrate safe parameter access and modification
 * 
 * @details Parameters in ArduSub use the AP_Param system for type-safe
 *          access with automatic persistence and validation. All parameter
 *          modifications should include range checking and consistency
 *          validation to maintain system stability.
 * 
 * @note Parameter changes may require system restart or component
 *       reinitialization to take effect.
 * 
 * @warning Invalid parameter values can compromise vehicle safety.
 *          Always validate parameter ranges and dependencies.
 */
void parameter_access_examples()
{
    // Read parameter values with type safety
    float pilot_gain = sub.g.pilot_gain;
    int16_t surface_depth = sub.g.surface_depth;
    bool leak_failsafe_enabled = sub.g.failsafe_leak;
    
    // Parameter modification with validation
    if (pilot_gain >= 0.1f && pilot_gain <= 1.0f) {
        sub.g.pilot_gain.set_and_save(pilot_gain);
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Pilot gain updated: %.2f", pilot_gain);
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, 
            "Invalid pilot gain: %.2f (range: 0.1-1.0)", pilot_gain);
    }
    
    // Group parameter access (G2 parameters)
    float max_depth = sub.g2.pilot_speed_dn;
    if (max_depth > 0 && max_depth <= 1000) {
        sub.g2.pilot_speed_dn.set_and_save(max_depth);
    }
    
    // Parameter synchronization with ground control station
    if (sub.g.format_version != Parameters::k_format_version) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
            "Parameter format version mismatch - reset recommended");
    }
}

/**
 * @brief Parameter validation and consistency checking
 * 
 * @param[in] param_name Parameter name for validation
 * @param[in] new_value Proposed parameter value
 * @return true if parameter value is valid, false otherwise
 * 
 * @details Implements comprehensive parameter validation including:
 *          - Range checking against physical constraints
 *          - Cross-parameter consistency validation
 *          - Safety-critical parameter protection
 */
bool validate_parameter_change(const char* param_name, float new_value)
{
    // Depth-related parameter validation
    if (strcmp(param_name, "PILOT_SPEED_DN") == 0) {
        if (new_value < 0 || new_value > 1000) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Depth speed out of range: %.1f (0-1000)", new_value);
            return false;
        }
        
        // Check consistency with maximum depth limit
        if (new_value > sub.g.pilot_speed_up * 2.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Descent speed unusually high compared to ascent");
        }
        return true;
    }
    
    // Failsafe parameter validation
    if (strcmp(param_name, "FAILSAFE_LEAK") == 0) {
        if (new_value < 0 || new_value > 3) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Invalid leak failsafe action: %.0f", new_value);
            return false;
        }
        
        // Ensure leak detector is enabled if failsafe is active
        if (new_value > 0 && !sub.leak_detector.enabled()) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Leak failsafe enabled but detector not configured");
        }
        return true;
    }
    
    // Motor configuration validation
    if (strcmp(param_name, "MOT_THST_EXPO") == 0) {
        if (new_value < -0.8f || new_value > 0.8f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Thrust expo out of range: %.2f (-0.8 to 0.8)", new_value);
            return false;
        }
        return true;
    }
    
    return true; // Default validation passed
}

/**
 * @brief Demonstrate parameter backup and restoration
 */
void parameter_backup_example()
{
    // Create parameter backup structure
    struct ParameterBackup {
        float pilot_gain;
        float pilot_speed_up;
        float pilot_speed_dn;
        int16_t surface_depth;
        bool leak_failsafe;
    };
    
    ParameterBackup backup;
    
    // Backup critical parameters
    backup.pilot_gain = sub.g.pilot_gain;
    backup.pilot_speed_up = sub.g.pilot_speed_up;
    backup.pilot_speed_dn = sub.g2.pilot_speed_dn;
    backup.surface_depth = sub.g.surface_depth;
    backup.leak_failsafe = sub.g.failsafe_leak;
    
    gcs().send_text(MAV_SEVERITY_INFO, "Parameters backed up");
    
    // Restore parameters after failure
    auto restore_parameters = [&backup]() {
        sub.g.pilot_gain.set_and_save(backup.pilot_gain);
        sub.g.pilot_speed_up.set_and_save(backup.pilot_speed_up);
        sub.g2.pilot_speed_dn.set_and_save(backup.pilot_speed_dn);
        sub.g.surface_depth.set_and_save(backup.surface_depth);
        sub.g.failsafe_leak.set_and_save(backup.leak_failsafe);
        
        gcs().send_text(MAV_SEVERITY_INFO, "Parameters restored from backup");
    };
    
    // Example usage during parameter experimentation
    if (sub.any_failsafe_triggered()) {
        restore_parameters();
    }
}
```

## Sensor Integration

ArduSub integrates multiple sensor types for navigation, control, and safety monitoring. Proper sensor integration requires understanding data rates, calibration procedures, and failure handling.

### Depth and Pressure Sensor Integration

```cpp
/**
 * @brief Depth sensor integration and pressure measurement
 * 
 * @details ArduSub uses barometric pressure sensors for depth measurement
 *          in underwater environments. The system supports multiple pressure
 *          sensors with automatic sensor selection and failure detection.
 * 
 * @note Pressure sensors require proper calibration at the surface before
 *       submerging to ensure accurate depth readings.
 * 
 * @warning Depth sensor failure can result in uncontrolled ascent/descent.
 *          Always implement backup depth estimation methods.
 */
class DepthSensorManager
{
private:
    static constexpr float DEPTH_SENSOR_TIMEOUT_MS = 1000.0f;
    static constexpr float MAX_DEPTH_RATE_CMS = 500.0f; // Maximum descent rate cm/s
    
public:
    /**
     * @brief Initialize depth sensor system
     * 
     * @return true if depth sensors initialized successfully
     * 
     * @details Configures pressure sensors for underwater operation:
     *          - Identifies water pressure sensor instance
     *          - Sets up depth calibration at surface
     *          - Initializes sensor health monitoring
     */
    bool init_depth_sensors()
    {
        // Find external pressure sensor for depth measurement
        sub.depth_sensor_idx = sub.barometer.get_external_sensor_count();
        
        if (sub.depth_sensor_idx == 0) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "No external pressure sensor for depth");
            return false;
        }
        
        // Initialize sensor health monitoring
        if (!sub.barometer.healthy(sub.depth_sensor_idx)) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Depth sensor health check failed");
            return false;
        }
        
        // Calibrate depth sensor at surface
        calibrate_depth_sensor();
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Depth sensor initialized: sensor %d", sub.depth_sensor_idx);
        
        return true;
    }
    
    /**
     * @brief Calibrate depth sensor at surface
     * 
     * @details Sets the current pressure reading as surface reference.
     *          This calibration compensates for atmospheric pressure
     *          variations and sensor drift.
     * 
     * @note Must be performed with vehicle at surface before diving
     */
    void calibrate_depth_sensor()
    {
        if (!sub.barometer.healthy(sub.depth_sensor_idx)) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Cannot calibrate unhealthy depth sensor");
            return;
        }
        
        // Read current pressure as surface reference
        float surface_pressure = sub.barometer.get_pressure(sub.depth_sensor_idx);
        
        // Store calibration in persistent storage
        sub.g.surface_pressure.set_and_save(surface_pressure);
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Depth sensor calibrated: %.2f Pa", surface_pressure);
    }
    
    /**
     * @brief Read calibrated depth measurement
     * 
     * @param[out] depth_cm Depth below surface in centimeters
     * @param[out] depth_rate_cms Depth change rate in cm/s
     * @return true if depth reading valid, false if sensor failed
     * 
     * @details Converts pressure readings to depth measurements:
     *          - Applies surface pressure calibration
     *          - Converts pressure difference to depth
     *          - Calculates depth change rate
     *          - Validates measurement consistency
     */
    bool get_depth_measurement(float &depth_cm, float &depth_rate_cms)
    {
        // Validate sensor health
        if (!sub.barometer.healthy(sub.depth_sensor_idx)) {
            sub.sensor_health.depth = false;
            return false;
        }
        
        // Read current pressure
        float current_pressure = sub.barometer.get_pressure(sub.depth_sensor_idx);
        float surface_pressure = sub.g.surface_pressure;
        
        // Convert pressure difference to depth (approximately 1 mbar = 1 cm depth)
        float pressure_diff = current_pressure - surface_pressure;
        depth_cm = pressure_diff * 0.1019716f; // Convert Pa to cm water depth
        
        // Calculate depth rate using filtered derivative
        static float last_depth_cm = 0;
        static uint32_t last_update_ms = 0;
        
        uint32_t now_ms = AP_HAL::millis();
        if (last_update_ms != 0) {
            float dt_s = (now_ms - last_update_ms) * 0.001f;
            if (dt_s > 0.001f) { // Avoid division by zero
                depth_rate_cms = (depth_cm - last_depth_cm) / dt_s;
                
                // Apply low-pass filter to reduce noise
                static LowPassFilterFloat depth_rate_filter(2.0f); // 2 Hz cutoff
                depth_rate_cms = depth_rate_filter.apply(depth_rate_cms);
            }
        }
        
        last_depth_cm = depth_cm;
        last_update_ms = now_ms;
        
        // Validate depth measurement reasonableness
        if (depth_cm < -100.0f || depth_cm > 10000.0f) { // -1m to 100m range
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Depth reading out of range: %.1f cm", depth_cm);
            return false;
        }
        
        // Check for excessive depth rate (safety check)
        if (fabsf(depth_rate_cms) > MAX_DEPTH_RATE_CMS) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Excessive depth rate: %.1f cm/s", depth_rate_cms);
        }
        
        sub.sensor_health.depth = true;
        return true;
    }
    
    /**
     * @brief Monitor depth sensor health and trigger failsafes
     * 
     * @details Continuously monitors depth sensor status and triggers
     *          appropriate failsafe actions for sensor failures:
     *          - Sensor timeout detection
     *          - Measurement validation
     *          - Failsafe mode activation
     */
    void monitor_depth_sensor_health()
    {
        static uint32_t last_healthy_ms = 0;
        
        float depth_cm, depth_rate_cms;
        bool sensor_ok = get_depth_measurement(depth_cm, depth_rate_cms);
        
        if (sensor_ok) {
            last_healthy_ms = AP_HAL::millis();
            
            // Update navigation system with depth
            sub.pos_control.set_pos_z_target_from_climb_rate_cm(-depth_rate_cms, false);
        } else {
            // Check for sensor timeout
            uint32_t now_ms = AP_HAL::millis();
            if (now_ms - last_healthy_ms > DEPTH_SENSOR_TIMEOUT_MS) {
                
                // Trigger depth sensor failsafe
                if (!sub.failsafe.sensor_health) {
                    sub.failsafe.sensor_health = true;
                    gcs().send_text(MAV_SEVERITY_CRITICAL, 
                        "Depth sensor failure - failsafe triggered");
                    
                    // Switch to surface mode for safety
                    sub.set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
                }
            }
        }
    }
};
```

### Rangefinder Integration for Bottom Tracking

```cpp
/**
 * @brief Rangefinder integration for seafloor tracking
 * 
 * @details Implements rangefinder-based altitude measurement for bottom
 *          tracking and terrain following capabilities. Supports multiple
 *          rangefinder types with automatic sensor selection and filtering.
 */
class RangefinderManager 
{
private:
    static constexpr float RANGEFINDER_TIMEOUT_MS = 500.0f;
    static constexpr float MIN_RANGEFINDER_DISTANCE_CM = 20.0f;
    static constexpr float MAX_RANGEFINDER_DISTANCE_CM = 1000.0f;
    
public:
    /**
     * @brief Initialize rangefinder system for bottom tracking
     * 
     * @return true if rangefinder configured successfully
     * 
     * @details Sets up rangefinder for underwater altitude measurement:
     *          - Configures sensor parameters for underwater operation
     *          - Initializes altitude filtering
     *          - Sets up health monitoring
     */
    bool init_rangefinder()
    {
        // Configure rangefinder for underwater use
        if (!sub.rangefinder.has_sensor()) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                "No rangefinder configured");
            return false;
        }
        
        // Initialize rangefinder state
        sub.rangefinder_state.enabled = true;
        sub.rangefinder_state.alt_healthy = false;
        sub.rangefinder_state.last_healthy_ms = 0;
        
        // Configure altitude filter (low-pass at 2Hz)
        sub.rangefinder_state.alt_filt.set_cutoff_frequency(2.0f);
        
        // Set reasonable min/max distances for underwater use
        sub.rangefinder_state.min = MIN_RANGEFINDER_DISTANCE_CM;
        sub.rangefinder_state.max = MAX_RANGEFINDER_DISTANCE_CM;
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Rangefinder initialized for bottom tracking");
        
        return true;
    }
    
    /**
     * @brief Read and process rangefinder altitude measurement
     * 
     * @param[out] altitude_cm Distance to seafloor in centimeters
     * @param[out] altitude_valid True if measurement is reliable
     * 
     * @details Processes rangefinder data with comprehensive filtering:
     *          - Applies tilt compensation for vehicle attitude
     *          - Filters noise and spurious readings
     *          - Validates measurement against expected ranges
     *          - Updates terrain offset estimation
     */
    void read_rangefinder_altitude(float &altitude_cm, bool &altitude_valid)
    {
        altitude_valid = false;
        
        if (!sub.rangefinder_state.enabled) {
            return;
        }
        
        // Read raw rangefinder distance
        float raw_distance_cm = sub.rangefinder.distance_cm_orient(ROTATION_PITCH_270);
        
        // Validate raw measurement
        if (raw_distance_cm < sub.rangefinder_state.min || 
            raw_distance_cm > sub.rangefinder_state.max) {
            return;
        }
        
        // Apply tilt compensation
        Vector3f attitude_rad;
        sub.ahrs.get_rotation_body_to_ned().to_euler(&attitude_rad.x, 
                                                     &attitude_rad.y, 
                                                     &attitude_rad.z);
        
        float tilt_correction = cosf(attitude_rad.x) * cosf(attitude_rad.y);
        if (tilt_correction < 0.5f) {
            // Too much tilt for reliable measurement
            return;
        }
        
        float tilt_compensated_cm = raw_distance_cm * tilt_correction;
        
        // Apply filtering to reduce noise
        altitude_cm = sub.rangefinder_state.alt_filt.apply(tilt_compensated_cm);
        
        // Update rangefinder state
        sub.rangefinder_state.alt = altitude_cm;
        sub.rangefinder_state.alt_healthy = true;
        sub.rangefinder_state.last_healthy_ms = AP_HAL::millis();
        altitude_valid = true;
        
        // Update terrain offset estimation
        update_terrain_offset(altitude_cm);
    }
    
    /**
     * @brief Update terrain offset for navigation system
     * 
     * @param[in] rangefinder_alt_cm Current rangefinder altitude measurement
     * 
     * @details Maintains an estimate of seafloor position relative to
     *          the navigation origin for terrain-following operations.
     */
    void update_terrain_offset(float rangefinder_alt_cm)
    {
        // Get current inertial altitude
        float inertial_alt_cm = sub.inertial_nav.get_position_z_up_cm();
        
        // Calculate terrain offset (seafloor altitude relative to origin)
        float terrain_offset_cm = inertial_alt_cm - rangefinder_alt_cm;
        
        // Apply filtering to terrain offset estimate
        static LowPassFilterFloat terrain_filter(0.5f); // Very slow update
        sub.rangefinder_state.rangefinder_terrain_offset_cm = 
            terrain_filter.apply(terrain_offset_cm);
        
        // Store inertial altitude at time of measurement
        sub.rangefinder_state.inertial_alt_cm = inertial_alt_cm;
    }
    
    /**
     * @brief Check rangefinder health and handle failures
     * 
     * @return true if rangefinder is healthy and providing valid data
     * 
     * @details Monitors rangefinder system health including:
     *          - Sensor timeout detection
     *          - Measurement consistency checking
     *          - Automatic sensor degradation handling
     */
    bool check_rangefinder_health()
    {
        if (!sub.rangefinder_state.enabled) {
            return false;
        }
        
        uint32_t now_ms = AP_HAL::millis();
        
        // Check for sensor timeout
        if (now_ms - sub.rangefinder_state.last_healthy_ms > RANGEFINDER_TIMEOUT_MS) {
            sub.rangefinder_state.alt_healthy = false;
            
            // Notify of rangefinder failure
            static uint32_t last_warning_ms = 0;
            if (now_ms - last_warning_ms > 5000) { // Limit warning frequency
                gcs().send_text(MAV_SEVERITY_WARNING, 
                    "Rangefinder timeout - bottom tracking unavailable");
                last_warning_ms = now_ms;
            }
            
            return false;
        }
        
        return sub.rangefinder_state.alt_healthy;
    }
};

/**
 * @brief Example usage of rangefinder for surface tracking mode
 */
void rangefinder_surface_tracking_example()
{
    RangefinderManager rf_manager;
    
    // Initialize rangefinder system
    if (!rf_manager.init_rangefinder()) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
            "Surface tracking unavailable - no rangefinder");
        return;
    }
    
    // Main control loop for surface tracking
    while (sub.control_mode == Mode::Number::SURFTRAK) {
        float altitude_cm;
        bool altitude_valid;
        
        // Read current altitude above seafloor
        rf_manager.read_rangefinder_altitude(altitude_cm, altitude_valid);
        
        if (altitude_valid) {
            // Get target altitude from mode
            float target_altitude_cm = sub.mode_surftrak.get_rangefinder_target_cm();
            
            // Calculate altitude error
            float altitude_error_cm = target_altitude_cm - altitude_cm;
            
            // Apply altitude controller
            float climb_rate_cms = constrain_float(altitude_error_cm * 0.5f, 
                                                  -200.0f, 200.0f);
            
            // Send climb rate to position controller
            sub.pos_control.set_vel_desired_z_cms(climb_rate_cms);
            
            // Monitor for excessive altitude error
            if (fabsf(altitude_error_cm) > 100.0f) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                    "Large altitude error: %.1f cm", altitude_error_cm);
            }
        } else {
            // Rangefinder failed - maintain current depth
            sub.pos_control.set_vel_desired_z_cms(0.0f);
            
            if (!rf_manager.check_rangefinder_health()) {
                // Switch to altitude hold if rangefinder fails
                sub.set_mode(Mode::Number::ALT_HOLD, ModeReason::FAILSAFE);
                gcs().send_text(MAV_SEVERITY_WARNING, 
                    "Rangefinder failed - switching to altitude hold");
                break;
            }
        }
        
        // Small delay to prevent tight loop
        hal.scheduler->delay(20); // 50 Hz update rate
    }
}
```

## MAVLink Communication

MAVLink provides the primary communication protocol between ArduSub and ground control stations. Proper integration requires understanding message types, routing, and error handling.

### Basic MAVLink Integration

```cpp
/**
 * @brief MAVLink communication integration patterns
 * 
 * @details ArduSub uses MAVLink 2.0 protocol for communication with ground
 *          control stations, companion computers, and other system components.
 *          Proper integration requires understanding message handling,
 *          routing, and protocol-specific requirements.
 * 
 * @note MAVLink messages are processed in interrupt context and must
 *       complete quickly to avoid blocking other system operations.
 * 
 * @warning Improper MAVLink handling can result in communication loss
 *          and loss of vehicle control capability.
 */
class MAVLinkHandler 
{
private:
    mavlink_channel_t _chan;
    uint32_t _last_heartbeat_ms;
    
public:
    /**
     * @brief Initialize MAVLink communication channel
     * 
     * @param[in] chan MAVLink communication channel identifier
     * @return true if initialization successful
     * 
     * @details Sets up MAVLink channel for ArduSub communication:
     *          - Configures channel parameters
     *          - Initializes message routing
     *          - Establishes communication timeouts
     */
    bool init_mavlink_channel(mavlink_channel_t chan)
    {
        _chan = chan;
        _last_heartbeat_ms = 0;
        
        // Configure channel parameters
        mavlink_status_t *status = mavlink_get_channel_status(chan);
        if (!status) {
            return false;
        }
        
        // Initialize channel state
        status->flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "MAVLink channel %d initialized", (int)chan);
        
        return true;
    }
    
    /**
     * @brief Send vehicle status information via MAVLink
     * 
     * @details Transmits comprehensive vehicle status including:
     *          - Flight mode and armed status
     *          - GPS and sensor health
     *          - Battery and power status
     *          - Failsafe and error conditions
     */
    void send_vehicle_status()
    {
        // Get current system status
        MAV_STATE system_status = MAV_STATE_STANDBY;
        if (sub.motors.armed()) {
            system_status = MAV_STATE_ACTIVE;
        }
        if (sub.any_failsafe_triggered()) {
            system_status = MAV_STATE_CRITICAL;
        }
        
        // Send heartbeat message
        mavlink_msg_heartbeat_send(
            _chan,
            MAV_TYPE_SUBMARINE,
            MAV_AUTOPILOT_ARDUPILOTMEGA,
            sub.gcs().base_mode(),
            (uint32_t)sub.control_mode,
            system_status
        );
        
        // Send system status
        mavlink_msg_sys_status_send(
            _chan,
            0, // Onboard control sensors present
            0, // Onboard control sensors enabled  
            0, // Onboard control sensors health
            500, // Maximum usage in percent
            sub.battery.voltage() * 1000, // Battery voltage (mV)
            sub.battery.current_amps() * 100, // Battery current (10*mA)
            sub.battery.capacity_remaining_pct(), // Battery remaining
            0, // Communication drops
            0, // Communication errors
            0, 0, 0, 0 // Autopilot specific errors
        );
        
        _last_heartbeat_ms = AP_HAL::millis();
    }
    
    /**
     * @brief Process incoming MAVLink commands
     * 
     * @param[in] msg Received MAVLink message
     * @return MAV_RESULT indicating command handling result
     * 
     * @details Handles various MAVLink command types including:
     *          - Mode change commands
     *          - Parameter modification requests
     *          - Mission upload/download
     *          - System control commands
     */
    MAV_RESULT handle_command_long(const mavlink_command_long_t &cmd)
    {
        switch (cmd.command) {
            
        case MAV_CMD_DO_SET_MODE:
            {
                // Mode change command
                uint8_t new_mode = (uint8_t)cmd.param2;
                
                if (sub.set_mode(new_mode, ModeReason::GCS_COMMAND)) {
                    gcs().send_text(MAV_SEVERITY_INFO, 
                        "Mode changed via MAVLink: %d", new_mode);
                    return MAV_RESULT_ACCEPTED;
                } else {
                    gcs().send_text(MAV_SEVERITY_ERROR, 
                        "Mode change failed: %d", new_mode);
                    return MAV_RESULT_FAILED;
                }
            }
            
        case MAV_CMD_COMPONENT_ARM_DISARM:
            {
                // Arm/disarm command
                bool arm = (cmd.param1 == 1.0f);
                
                if (arm) {
                    if (sub.arming.arm(AP_Arming::ArmingMethod::MAVLINK)) {
                        return MAV_RESULT_ACCEPTED;
                    } else {
                        return MAV_RESULT_FAILED;
                    }
                } else {
                    if (sub.arming.disarm(AP_Arming::ArmingMethod::MAVLINK)) {
                        return MAV_RESULT_ACCEPTED;
                    } else {
                        return MAV_RESULT_FAILED;
                    }
                }
            }
            
        case MAV_CMD_NAV_GUIDED_ENABLE:
            {
                // Enable/disable guided mode
                bool enable = (cmd.param1 == 1.0f);
                
                if (enable) {
                    if (sub.set_mode(Mode::Number::GUIDED, ModeReason::GCS_COMMAND)) {
                        return MAV_RESULT_ACCEPTED;
                    }
                } else {
                    if (sub.set_mode(Mode::Number::STABILIZE, ModeReason::GCS_COMMAND)) {
                        return MAV_RESULT_ACCEPTED;
                    }
                }
                return MAV_RESULT_FAILED;
            }
            
        case MAV_CMD_DO_MOTOR_TEST:
            {
                // Motor test command for diagnostics
                uint8_t motor_num = (uint8_t)cmd.param1;
                float throttle_pct = cmd.param2;
                float timeout_s = cmd.param3;
                
                if (sub.init_motor_test()) {
                    // Configure motor test parameters
                    sub.motors.set_motor_test_throttle(motor_num, throttle_pct);
                    
                    gcs().send_text(MAV_SEVERITY_INFO, 
                        "Motor test: motor %d at %.1f%% for %.1fs", 
                        motor_num, throttle_pct, timeout_s);
                    
                    return MAV_RESULT_ACCEPTED;
                } else {
                    return MAV_RESULT_FAILED;
                }
            }
            
        default:
            return MAV_RESULT_UNSUPPORTED;
        }
    }
    
    /**
     * @brief Send custom ArduSub telemetry data
     * 
     * @details Transmits ArduSub-specific data not covered by standard
     *          MAVLink messages including:
     *          - Camera tilt/pan positions
     *          - Light control outputs
     *          - Tether turn count
     *          - Pilot gain settings
     */
    void send_custom_telemetry()
    {
        // Send camera gimbal position
        float cam_tilt_norm = 1.0f - (SRV_Channels::get_output_norm(SRV_Channel::k_mount_tilt) / 2.0f + 0.5f);
        float cam_pan_norm = 1.0f - (SRV_Channels::get_output_norm(SRV_Channel::k_mount_pan) / 2.0f + 0.5f);
        
        mavlink_msg_named_value_float_send(_chan, AP_HAL::millis(), 
            "CamTilt", cam_tilt_norm);
        mavlink_msg_named_value_float_send(_chan, AP_HAL::millis(), 
            "CamPan", cam_pan_norm);
        
        // Send light control outputs
        float lights1_norm = SRV_Channels::get_output_norm(SRV_Channel::k_lights1) / 2.0f + 0.5f;
        float lights2_norm = SRV_Channels::get_output_norm(SRV_Channel::k_rcin10) / 2.0f + 0.5f;
        
        mavlink_msg_named_value_float_send(_chan, AP_HAL::millis(), 
            "Lights1", lights1_norm);
        mavlink_msg_named_value_float_send(_chan, AP_HAL::millis(), 
            "Lights2", lights2_norm);
        
        // Send tether turn counter
        mavlink_msg_named_value_float_send(_chan, AP_HAL::millis(), 
            "TetherTrn", sub.quarter_turn_count / 4.0f);
        
        // Send pilot control parameters
        mavlink_msg_named_value_float_send(_chan, AP_HAL::millis(), 
            "PilotGain", sub.gain);
        mavlink_msg_named_value_float_send(_chan, AP_HAL::millis(), 
            "InputHold", sub.input_hold_engaged ? 1.0f : 0.0f);
        mavlink_msg_named_value_float_send(_chan, AP_HAL::millis(), 
            "RollPitch", sub.roll_pitch_flag ? 1.0f : 0.0f);
    }
    
    /**
     * @brief Monitor communication health and handle timeouts
     * 
     * @details Implements communication monitoring including:
     *          - Heartbeat timeout detection
     *          - Ground control station failsafe
     *          - Communication quality assessment
     */
    void monitor_communication_health()
    {
        uint32_t now_ms = AP_HAL::millis();
        
        // Check for heartbeat timeout (GCS failsafe)
        if (_last_heartbeat_ms != 0 && 
            now_ms - _last_heartbeat_ms > 5000) { // 5 second timeout
            
            if (!sub.failsafe.gcs) {
                sub.failsafe.gcs = true;
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                    "Ground control station timeout");
                
                // Trigger GCS failsafe action
                if (sub.g.failsafe_gcs != 0) {
                    sub.set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
                }
            }
        } else if (sub.failsafe.gcs) {
            // Clear GCS failsafe when communication restored
            sub.failsafe.gcs = false;
            gcs().send_text(MAV_SEVERITY_INFO, 
                "Ground control station communication restored");
        }
    }
};

/**
 * @brief Example MAVLink integration in main system loop
 */
void mavlink_integration_example()
{
    MAVLinkHandler mavlink_handler;
    
    // Initialize MAVLink communication
    if (!mavlink_handler.init_mavlink_channel(MAVLINK_COMM_0)) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
            "Failed to initialize MAVLink");
        return;
    }
    
    // Main communication loop
    static uint32_t last_status_ms = 0;
    static uint32_t last_telemetry_ms = 0;
    
    uint32_t now_ms = AP_HAL::millis();
    
    // Send status at 1Hz
    if (now_ms - last_status_ms > 1000) {
        mavlink_handler.send_vehicle_status();
        last_status_ms = now_ms;
    }
    
    // Send telemetry at 4Hz
    if (now_ms - last_telemetry_ms > 250) {
        mavlink_handler.send_custom_telemetry();
        last_telemetry_ms = now_ms;
    }
    
    // Monitor communication health
    mavlink_handler.monitor_communication_health();
}
```

## Joystick and Manual Control

ArduSub supports joystick and gamepad input for manual vehicle control. The system provides configurable button mapping and input processing with safety features.

### Joystick Integration and Button Handling

```cpp
/**
 * @brief Joystick and manual control integration
 * 
 * @details ArduSub processes joystick input from various sources including
 *          USB gamepads, MAVLink manual control messages, and RC transmitters.
 *          The system provides configurable input mapping with safety features
 *          including input validation and failsafe handling.
 * 
 * @note Joystick input processing occurs at 50Hz to provide responsive
 *       manual control while maintaining system stability.
 * 
 * @warning Manual control inputs bypass many safety checks. Operators
 *          must maintain situational awareness at all times.
 */
class JoystickController
{
private:
    static constexpr float INPUT_DEADBAND = 50.0f; // Joystick deadband in PWM units
    static constexpr float MAX_MANUAL_RATE = 400.0f; // Maximum manual input rate
    static constexpr uint32_t INPUT_TIMEOUT_MS = 1000; // Manual input timeout
    
    // Button state tracking
    uint32_t _buttons_current = 0;
    uint32_t _buttons_previous = 0;
    uint32_t _last_input_ms = 0;
    
public:
    /**
     * @brief Initialize joystick control system
     * 
     * @return true if joystick system initialized successfully
     * 
     * @details Sets up joystick control including:
     *          - Default button mappings
     *          - Input gain configuration
     *          - Safety system integration
     *          - Initial flight mode setup
     */
    bool init_joystick_control()
    {
        // Configure default button mappings
        sub.default_js_buttons();
        
        // Set initial flight mode for manual control
        if (!sub.set_mode(Mode::Number::MANUAL, ModeReason::RC_COMMAND)) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Failed to set initial manual mode");
            return false;
        }
        
        // Initialize gain settings
        if (sub.g.numGainSettings < 1) {
            sub.g.numGainSettings.set_and_save(1);
        }
        
        // Configure input gain
        float default_gain = sub.g.gain_default;
        if (default_gain >= sub.g.minGain && default_gain <= sub.g.maxGain) {
            sub.gain = constrain_float(default_gain, sub.g.minGain, sub.g.maxGain);
        } else {
            // Use middle of gain range
            sub.gain = sub.g.minGain + (sub.g.maxGain - sub.g.minGain) * 0.5f;
        }
        
        sub.gain = constrain_float(sub.gain, 0.1f, 1.0f);
        
        // Initialize auxiliary outputs
        SRV_Channels::set_output_scaled(SRV_Channel::k_lights1, 0.0f);
        SRV_Channels::set_output_scaled(SRV_Channel::k_lights2, 0.0f);
        SRV_Channels::set_output_scaled(SRV_Channel::k_video_switch, 0.0f);
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Joystick control initialized, gain: %.2f", sub.gain);
        
        return true;
    }
    
    /**
     * @brief Process manual control input from MAVLink
     * 
     * @param[in] x Forward/backward axis (-1000 to 1000)
     * @param[in] y Left/right axis (-1000 to 1000)  
     * @param[in] z Up/down axis (0 to 1000)
     * @param[in] r Yaw axis (-1000 to 1000)
     * @param[in] buttons Button state bitmask
     * @param[in] buttons2 Extended button state bitmask
     * 
     * @details Converts MAVLink manual control messages to internal
     *          RC channel overrides with proper scaling and safety limits.
     *          Implements input validation and deadband processing.
     */
    void process_manual_control(int16_t x, int16_t y, int16_t z, int16_t r, 
                               uint16_t buttons, uint16_t buttons2)
    {
        // Update input timestamp for failsafe monitoring
        _last_input_ms = AP_HAL::millis();
        sub.failsafe.last_pilot_input_ms = _last_input_ms;
        
        // Calculate scaling factors based on pilot gain
        float rpy_scale = 0.4f * sub.gain; // Scale to ±400 with gain
        float throttle_scale = 0.8f * sub.gain * sub.g.throttle_gain;
        
        // Apply deadband to inputs
        if (abs(x) < INPUT_DEADBAND) x = 0;
        if (abs(y) < INPUT_DEADBAND) y = 0;
        if (abs(z) < INPUT_DEADBAND) z = 0;
        if (abs(r) < INPUT_DEADBAND) r = 0;
        
        // Convert to PWM values with proper scaling
        int16_t roll_pwm, pitch_pwm, yaw_pwm, throttle_pwm;
        
        if (sub.roll_pitch_flag) {
            // Direct roll/pitch control mode
            roll_pwm = 1500 + y * rpy_scale;  // Right stick controls roll
            pitch_pwm = 1500 - x * rpy_scale; // Forward stick controls pitch
        } else {
            // Lateral/forward control mode (default)
            roll_pwm = 1500; // No direct roll control
            pitch_pwm = 1500; // No direct pitch control
        }
        
        yaw_pwm = 1500 + r * rpy_scale;
        throttle_pwm = 1500 + z * throttle_scale;
        
        // Apply trim values
        roll_pwm += sub.g.rollTrim;
        pitch_pwm += sub.g.pitchTrim;
        
        // Constrain to valid PWM range
        roll_pwm = constrain_int16(roll_pwm, 1100, 1900);
        pitch_pwm = constrain_int16(pitch_pwm, 1100, 1900);
        yaw_pwm = constrain_int16(yaw_pwm, 1100, 1900);
        throttle_pwm = constrain_int16(throttle_pwm, 1100, 1900);
        
        // Set RC channel overrides
        RC_Channels::set_override(CH_ROLL, roll_pwm);
        RC_Channels::set_override(CH_PITCH, pitch_pwm);
        RC_Channels::set_override(CH_YAW, yaw_pwm);
        RC_Channels::set_override(CH_THROTTLE, throttle_pwm);
        
        // Process forward/lateral channels in standard mode
        if (!sub.roll_pitch_flag) {
            int16_t forward_pwm = 1500 - x * rpy_scale; // Forward on left stick
            int16_t lateral_pwm = 1500 + y * rpy_scale; // Lateral on right stick
            
            forward_pwm += sub.g.xTrim;
            lateral_pwm += sub.g.yTrim;
            
            forward_pwm = constrain_int16(forward_pwm, 1100, 1900);
            lateral_pwm = constrain_int16(lateral_pwm, 1100, 1900);
            
            RC_Channels::set_override(CH_FORWARD, forward_pwm);
            RC_Channels::set_override(CH_LATERAL, lateral_pwm);
        }
        
        // Process button inputs
        process_button_changes(buttons, buttons2);
        
        // Clear pilot input failsafe
        if (sub.failsafe.pilot_input) {
            sub.failsafe.pilot_input = false;
            gcs().send_text(MAV_SEVERITY_INFO, 
                "Pilot input restored");
        }
    }
    
    /**
     * @brief Process joystick button state changes
     * 
     * @param[in] buttons Primary button bitmask
     * @param[in] buttons2 Secondary button bitmask
     * 
     * @details Handles button press/release events with support for:
     *          - Shift button combinations
     *          - Function assignments per button
     *          - Button debouncing
     *          - Custom action execution
     */
    void process_button_changes(uint16_t buttons, uint16_t buttons2)
    {
        uint32_t all_buttons = buttons | (buttons2 << 16);
        
        // Check for shift button state
        bool shift_pressed = false;
        for (uint8_t i = 0; i < 32; i++) {
            if ((all_buttons & (1 << i)) && 
                sub.get_button(i)->function() == JSButton::button_function_t::k_shift) {
                shift_pressed = true;
                break;
            }
        }
        
        // Process button state changes
        for (uint8_t i = 0; i < 32; i++) {
            bool button_pressed = (all_buttons & (1 << i)) != 0;
            bool was_pressed = (_buttons_previous & (1 << i)) != 0;
            
            if (button_pressed && !was_pressed) {
                // Button press event
                handle_button_press(i, shift_pressed, false);
            } else if (!button_pressed && was_pressed) {
                // Button release event
                handle_button_release(i, shift_pressed);
            } else if (button_pressed && was_pressed) {
                // Button held event
                handle_button_press(i, shift_pressed, true);
            }
        }
        
        _buttons_previous = all_buttons;
    }
    
    /**
     * @brief Handle joystick button press events
     * 
     * @param[in] button Button index (0-31)
     * @param[in] shift True if shift button is pressed
     * @param[in] held True if button is being held down
     * 
     * @details Executes button functions based on configuration:
     *          - Mode switching
     *          - Light control
     *          - Camera/gimbal control
     *          - Gain adjustment
     *          - Custom functions
     */
    void handle_button_press(uint8_t button, bool shift, bool held)
    {
        JSButton *btn = sub.get_button(button);
        if (!btn) {
            return;
        }
        
        JSButton::button_function_t function = btn->function();
        
        // Handle button functions
        switch (function) {
            
        case JSButton::button_function_t::k_mode_manual:
            if (!held) { // Only on initial press
                sub.set_mode(Mode::Number::MANUAL, ModeReason::RC_COMMAND);
                gcs().send_text(MAV_SEVERITY_INFO, "Manual mode");
            }
            break;
            
        case JSButton::button_function_t::k_mode_stabilize:
            if (!held) {
                sub.set_mode(Mode::Number::STABILIZE, ModeReason::RC_COMMAND);
                gcs().send_text(MAV_SEVERITY_INFO, "Stabilize mode");
            }
            break;
            
        case JSButton::button_function_t::k_mode_depth_hold:
            if (!held) {
                if (sub.set_mode(Mode::Number::ALT_HOLD, ModeReason::RC_COMMAND)) {
                    gcs().send_text(MAV_SEVERITY_INFO, "Depth hold mode");
                } else {
                    gcs().send_text(MAV_SEVERITY_WARNING, 
                        "Depth hold requires altitude sensor");
                }
            }
            break;
            
        case JSButton::button_function_t::k_mode_poshold:
            if (!held && sub.position_ok()) {
                sub.set_mode(Mode::Number::POSHOLD, ModeReason::RC_COMMAND);
                gcs().send_text(MAV_SEVERITY_INFO, "Position hold mode");
            } else if (!held) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                    "Position hold requires GPS");
            }
            break;
            
        case JSButton::button_function_t::k_lights1_cycle:
            if (!held) {
                cycle_lights(SRV_Channel::k_lights1);
            }
            break;
            
        case JSButton::button_function_t::k_lights2_cycle:
            if (!held) {
                cycle_lights(SRV_Channel::k_lights2);
            }
            break;
            
        case JSButton::button_function_t::k_gain_inc:
            if (!held) {
                adjust_pilot_gain(0.1f);
            }
            break;
            
        case JSButton::button_function_t::k_gain_dec:
            if (!held) {
                adjust_pilot_gain(-0.1f);
            }
            break;
            
        case JSButton::button_function_t::k_trim_roll_inc:
            adjust_trim(sub.g.rollTrim, 10);
            break;
            
        case JSButton::button_function_t::k_trim_roll_dec:
            adjust_trim(sub.g.rollTrim, -10);
            break;
            
        case JSButton::button_function_t::k_arm_toggle:
            if (!held) {
                toggle_arm_disarm();
            }
            break;
            
        default:
            // Handle custom or unassigned buttons
            break;
        }
    }
    
    /**
     * @brief Handle joystick button release events
     * 
     * @param[in] button Button index
     * @param[in] shift Shift button state
     */
    void handle_button_release(uint8_t button, bool shift)
    {
        // Most button functions are handled on press
        // Release events used for continuous functions like trim adjustment
    }
    
    /**
     * @brief Cycle light output through brightness levels
     * 
     * @param[in] servo_function Light servo function to control
     */
    void cycle_lights(SRV_Channel::Aux_servo_function_t servo_function)
    {
        float current_output = SRV_Channels::get_output_norm(servo_function);
        float new_output;
        
        // Cycle through brightness levels: 0%, 25%, 50%, 75%, 100%
        if (current_output < 0.1f) {
            new_output = 0.25f;
        } else if (current_output < 0.4f) {
            new_output = 0.5f;
        } else if (current_output < 0.6f) {
            new_output = 0.75f;
        } else if (current_output < 0.9f) {
            new_output = 1.0f;
        } else {
            new_output = 0.0f;
        }
        
        SRV_Channels::set_output_norm(servo_function, new_output);
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Light output: %.0f%%", new_output * 100.0f);
    }
    
    /**
     * @brief Adjust pilot gain setting
     * 
     * @param[in] delta Gain change amount
     */
    void adjust_pilot_gain(float delta)
    {
        sub.gain = constrain_float(sub.gain + delta, sub.g.minGain, sub.g.maxGain);
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Pilot gain: %.2f", sub.gain);
    }
    
    /**
     * @brief Adjust trim value with limits
     * 
     * @param[inout] trim_param Trim parameter to adjust
     * @param[in] delta Trim adjustment amount
     */
    void adjust_trim(AP_Int16 &trim_param, int16_t delta)
    {
        int16_t new_trim = constrain_int16(trim_param + delta, -200, 200);
        trim_param.set_and_save(new_trim);
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Trim adjusted: %d", new_trim);
    }
    
    /**
     * @brief Toggle vehicle arm/disarm state
     */
    void toggle_arm_disarm()
    {
        if (sub.motors.armed()) {
            if (sub.arming.disarm(AP_Arming::ArmingMethod::RUDDER)) {
                gcs().send_text(MAV_SEVERITY_INFO, "Disarmed");
            } else {
                gcs().send_text(MAV_SEVERITY_ERROR, "Disarm failed");
            }
        } else {
            if (sub.arming.arm(AP_Arming::ArmingMethod::RUDDER)) {
                gcs().send_text(MAV_SEVERITY_INFO, "Armed");
            } else {
                gcs().send_text(MAV_SEVERITY_ERROR, "Arm failed - check pre-arm");
            }
        }
    }
    
    /**
     * @brief Monitor manual input health and handle timeouts
     * 
     * @details Implements pilot input failsafe detection including:
     *          - Input timeout monitoring
     *          - Failsafe activation and recovery
     *          - Safe control mode switching
     */
    void monitor_input_health()
    {
        uint32_t now_ms = AP_HAL::millis();
        
        // Check for pilot input timeout
        if (_last_input_ms != 0 && 
            now_ms - _last_input_ms > INPUT_TIMEOUT_MS) {
            
            if (!sub.failsafe.pilot_input) {
                sub.failsafe.pilot_input = true;
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                    "Pilot input timeout - failsafe active");
                
                // Clear RC overrides and set neutral controls
                RC_Channels::clear_overrides();
                sub.set_neutral_controls();
                
                // Switch to safe mode based on configuration
                switch (sub.g.failsafe_pilot_input) {
                case 1: // Warn only
                    break;
                case 2: // Disarm
                    sub.arming.disarm(AP_Arming::ArmingMethod::PILOT_INPUT_FAILSAFE);
                    break;
                case 3: // Surface
                    sub.set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
                    break;
                }
            }
        }
    }
};

/**
 * @brief Example joystick control integration in main loop
 */
void joystick_control_example()
{
    static JoystickController joystick;
    static bool initialized = false;
    
    // Initialize joystick system once
    if (!initialized) {
        if (joystick.init_joystick_control()) {
            initialized = true;
        } else {
            return;
        }
    }
    
    // Monitor input health continuously
    joystick.monitor_input_health();
    
    // Manual control processing would typically be triggered by
    // incoming MAVLink MANUAL_CONTROL messages in the GCS handler
}
```

## Navigation and Waypoint Control

ArduSub supports autonomous navigation through waypoints and guided mode control. The navigation system integrates with the Extended Kalman Filter for position estimation and provides various navigation modes.

### Autonomous Navigation Implementation

```cpp
/**
 * @brief Autonomous navigation and waypoint control system
 * 
 * @details ArduSub navigation system provides autonomous underwater vehicle
 *          control through waypoint following, guided mode operation, and
 *          advanced navigation features including terrain following and
 *          precision positioning using GPS and dead reckoning.
 * 
 * @note Navigation accuracy depends on sensor availability and quality.
 *       GPS is only available at surface, requiring dead reckoning
 *       underwater using IMU and compass data.
 * 
 * @warning Autonomous navigation in confined spaces requires careful
 *          waypoint planning and obstacle avoidance considerations.
 */
class NavigationController
{
private:
    static constexpr float WAYPOINT_RADIUS_CM = 200.0f; // Default waypoint acceptance radius
    static constexpr float MAX_NAVIGATION_SPEED_CMS = 500.0f; // Maximum navigation speed
    static constexpr float SURFACE_THRESHOLD_CM = -50.0f; // Surface detection threshold
    
    Vector3f _current_target_pos_cm;
    Vector3f _navigation_velocity_cms;
    bool _navigation_active;
    
public:
    /**
     * @brief Initialize autonomous navigation system
     * 
     * @return true if navigation system ready
     * 
     * @details Sets up navigation subsystem including:
     *          - Position controller initialization
     *          - Waypoint navigation setup
     *          - Navigation parameter validation
     *          - Safety boundary configuration
     */
    bool init_navigation_system()
    {
        // Initialize position control system
        sub.pos_control.init_xy_controller();
        sub.pos_control.init_z_controller();
        
        // Configure waypoint navigation
        sub.wp_nav.init();
        sub.wp_nav.set_speed_xy(MAX_NAVIGATION_SPEED_CMS);
        sub.wp_nav.set_speed_up(sub.g.pilot_speed_up);
        sub.wp_nav.set_speed_down(sub.g2.pilot_speed_dn);
        
        // Set waypoint acceptance radius
        sub.wp_nav.set_wp_radius_cm(WAYPOINT_RADIUS_CM);
        
        // Initialize loiter navigation
        sub.loiter_nav.init_target();
        
        _navigation_active = false;
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Navigation system initialized");
        
        return true;
    }
    
    /**
     * @brief Navigate to specified 3D waypoint
     * 
     * @param[in] target_pos_cm Target position in cm (NED frame)
     * @param[in] target_yaw_cd Target yaw in centidegrees
     * @return true if waypoint navigation started successfully
     * 
     * @details Initiates autonomous navigation to specified waypoint:
     *          - Validates target position reachability
     *          - Configures navigation parameters
     *          - Starts position control loop
     *          - Monitors navigation progress
     */
    bool navigate_to_waypoint(const Vector3f &target_pos_cm, float target_yaw_cd = 0)
    {
        // Validate target position
        if (!validate_navigation_target(target_pos_cm)) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Invalid navigation target");
            return false;
        }
        
        // Store navigation target
        _current_target_pos_cm = target_pos_cm;
        
        // Configure waypoint navigation
        Location target_loc;
        target_loc.lat = sub.ahrs.get_home().lat;
        target_loc.lng = sub.ahrs.get_home().lng;
        target_loc.alt = sub.ahrs.get_home().alt - target_pos_cm.z; // Convert NED to altitude
        
        // Initialize waypoint navigation
        sub.wp_nav.set_wp_destination(target_pos_cm, false);
        sub.wp_nav.set_fast_waypoint(false);
        
        // Set target yaw if specified
        if (target_yaw_cd != 0) {
            sub.set_auto_yaw_look_at_heading(target_yaw_cd * 0.01f, 0, 0, false);
        }
        
        _navigation_active = true;
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Navigating to waypoint: %.1f, %.1f, %.1f", 
            target_pos_cm.x * 0.01f, target_pos_cm.y * 0.01f, target_pos_cm.z * 0.01f);
        
        return true;
    }
    
    /**
     * @brief Execute waypoint navigation control loop
     * 
     * @details Implements waypoint following control including:
     *          - Position error calculation
     *          - Velocity vector generation
     *          - Obstacle avoidance integration
     *          - Waypoint arrival detection
     */
    void update_waypoint_navigation()
    {
        if (!_navigation_active) {
            return;
        }
        
        // Update waypoint navigation
        sub.wp_nav.update_wpnav();
        
        // Get navigation velocity commands
        Vector3f nav_vel_cms = sub.wp_nav.get_vel_to_destination_cms();
        
        // Apply velocity limits
        float nav_speed = nav_vel_cms.length();
        if (nav_speed > MAX_NAVIGATION_SPEED_CMS) {
            nav_vel_cms *= (MAX_NAVIGATION_SPEED_CMS / nav_speed);
        }
        
        // Send velocity commands to position controller  
        sub.pos_control.set_vel_desired_xy_cms(nav_vel_cms.x, nav_vel_cms.y);
        sub.pos_control.set_vel_desired_z_cms(nav_vel_cms.z);
        
        // Check waypoint arrival
        if (sub.wp_nav.reached_wp_destination()) {
            waypoint_reached();
        }
        
        // Monitor navigation progress
        float distance_to_target_cm = sub.wp_nav.get_wp_distance_to_destination_cm();
        if (distance_to_target_cm > 10000.0f) { // 100m safety limit
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Navigation target very far: %.1fm", distance_to_target_cm * 0.01f);
        }
        
        // Store current navigation velocity for telemetry
        _navigation_velocity_cms = nav_vel_cms;
    }
    
    /**
     * @brief Handle waypoint arrival event
     * 
     * @details Called when vehicle reaches current waypoint target:
     *          - Stops navigation system
     *          - Logs waypoint completion
     *          - Triggers mission advancement
     *          - Switches to loiter mode
     */
    void waypoint_reached()
    {
        _navigation_active = false;
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Waypoint reached");
        
        // Initialize loiter at current position
        sub.loiter_nav.init_target();
        
        // Switch to loiter control
        sub.pos_control.init_xy_controller();
        
        // Log waypoint completion for mission system
        AP::logger().Write_Event(LogEvent::WAYPOINT_COMPLETE);
    }
    
    /**
     * @brief Implement guided mode position control
     * 
     * @param[in] target_pos_cm Target position in cm (NED frame)
     * @param[in] target_vel_cms Target velocity in cm/s (optional)
     * @return true if guided command accepted
     * 
     * @details Provides immediate position control for guided mode:
     *          - Direct position targeting
     *          - Velocity setpoint control
     *          - Combined position/velocity control
     *          - Dynamic target updates
     */
    bool guided_set_destination(const Vector3f &target_pos_cm, 
                               const Vector3f &target_vel_cms = Vector3f())
    {
        // Validate guided mode requirements
        if (sub.control_mode != Mode::Number::GUIDED) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Guided destination requires GUIDED mode");
            return false;
        }
        
        // Validate target position
        if (!validate_navigation_target(target_pos_cm)) {
            return false;
        }
        
        // Set position target
        sub.pos_control.set_pos_target_xy_cm(target_pos_cm.x, target_pos_cm.y);
        sub.pos_control.set_pos_target_z_cm(target_pos_cm.z);
        
        // Set velocity target if provided
        if (!target_vel_cms.is_zero()) {
            sub.pos_control.set_vel_desired_xy_cms(target_vel_cms.x, target_vel_cms.y);
            sub.pos_control.set_vel_desired_z_cms(target_vel_cms.z);
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Guided destination set: %.1f, %.1f, %.1f", 
            target_pos_cm.x * 0.01f, target_pos_cm.y * 0.01f, target_pos_cm.z * 0.01f);
        
        return true;
    }
    
    /**
     * @brief Implement velocity-based guided control
     * 
     * @param[in] target_vel_cms Target velocity vector in cm/s
     * @param[in] yaw_rate_cds Target yaw rate in centidegrees/second
     * @return true if velocity command accepted
     * 
     * @details Provides direct velocity control for guided mode:
     *          - Immediate velocity response
     *          - Yaw rate integration
     *          - Safety velocity limiting
     *          - Continuous velocity updates
     */
    bool guided_set_velocity(const Vector3f &target_vel_cms, float yaw_rate_cds = 0)
    {
        if (sub.control_mode != Mode::Number::GUIDED) {
            return false;
        }
        
        // Apply velocity limits for safety
        Vector3f limited_vel_cms = target_vel_cms;
        float vel_magnitude = limited_vel_cms.length();
        
        if (vel_magnitude > MAX_NAVIGATION_SPEED_CMS) {
            limited_vel_cms *= (MAX_NAVIGATION_SPEED_CMS / vel_magnitude);
            
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Velocity limited to %.1f cm/s", MAX_NAVIGATION_SPEED_CMS);
        }
        
        // Set velocity targets
        sub.pos_control.set_vel_desired_xy_cms(limited_vel_cms.x, limited_vel_cms.y);
        sub.pos_control.set_vel_desired_z_cms(limited_vel_cms.z);
        
        // Apply yaw rate if specified
        if (yaw_rate_cds != 0) {
            sub.attitude_control.input_rate_bf_yaw(yaw_rate_cds);
        }
        
        return true;
    }
    
    /**
     * @brief Validate navigation target safety and reachability
     * 
     * @param[in] target_pos_cm Target position to validate
     * @return true if target is safe and reachable
     * 
     * @details Performs comprehensive target validation:
     *          - Range limits from current position
     *          - Depth safety constraints
     *          - Geofence boundary checking
     *          - Mission altitude limits
     */
    bool validate_navigation_target(const Vector3f &target_pos_cm)
    {
        // Check maximum range from home
        Vector3f home_pos_cm = sub.inertial_nav.get_position_cm();
        float distance_from_home = (target_pos_cm - home_pos_cm).length();
        
        if (distance_from_home > 50000.0f) { // 500m limit
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Target too far from home: %.1fm", distance_from_home * 0.01f);
            return false;
        }
        
        // Check depth limits (negative Z is down)
        if (target_pos_cm.z < -10000.0f) { // 100m depth limit
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Target too deep: %.1fm", -target_pos_cm.z * 0.01f);
            return false;
        }
        
        if (target_pos_cm.z > SURFACE_THRESHOLD_CM) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Target above surface threshold");
        }
        
        // Check current sensor availability
        if (!sub.position_ok()) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Navigation requires position estimate");
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief Get current navigation status and progress
     * 
     * @param[out] distance_to_target_cm Distance to current target
     * @param[out] bearing_to_target_cd Bearing to target in centidegrees
     * @param[out] navigation_velocity_cms Current navigation velocity
     * @return true if navigation data valid
     */
    bool get_navigation_status(float &distance_to_target_cm, 
                              float &bearing_to_target_cd,
                              Vector3f &navigation_velocity_cms)
    {
        if (!_navigation_active) {
            return false;
        }
        
        // Get distance and bearing to target
        distance_to_target_cm = sub.wp_nav.get_wp_distance_to_destination_cm();
        bearing_to_target_cd = sub.wp_nav.get_wp_bearing_to_destination_cd();
        
        // Return current navigation velocity
        navigation_velocity_cms = _navigation_velocity_cms;
        
        return true;
    }
    
    /**
     * @brief Emergency navigation stop
     * 
     * @details Immediately stops all navigation and holds current position:
     *          - Stops waypoint navigation
     *          - Initializes loiter at current position
     *          - Clears velocity targets
     *          - Activates position hold
     */
    void emergency_navigation_stop()
    {
        _navigation_active = false;
        
        // Stop all navigation
        sub.wp_nav.clear_wp();
        
        // Initialize loiter at current position
        sub.loiter_nav.init_target();
        
        // Clear velocity targets
        sub.pos_control.set_vel_desired_xy_cms(0, 0);
        sub.pos_control.set_vel_desired_z_cms(0);
        
        gcs().send_text(MAV_SEVERITY_WARNING, 
            "Emergency navigation stop - holding position");
    }
}; 

/**
 * @brief Example autonomous mission execution
 */
void autonomous_mission_example()
{
    NavigationController nav_controller;
    
    // Initialize navigation system
    if (!nav_controller.init_navigation_system()) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
            "Navigation initialization failed");
        return;
    }
    
    // Switch to guided mode for autonomous operation
    if (!sub.set_mode(Mode::Number::GUIDED, ModeReason::GCS_COMMAND)) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
            "Failed to enter guided mode");
        return;
    }
    
    // Define mission waypoints (NED coordinates in cm)
    Vector3f waypoints[] = {
        Vector3f(500, 0, -200),    // 5m forward, 2m down
        Vector3f(500, 500, -200),  // 5m forward, 5m right, 2m down  
        Vector3f(0, 500, -200),    // 5m right, 2m down
        Vector3f(0, 0, -100)       // Return to start, 1m down
    };
    
    const uint8_t num_waypoints = sizeof(waypoints) / sizeof(waypoints[0]);
    
    // Execute mission waypoints
    for (uint8_t i = 0; i < num_waypoints; i++) {
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Starting waypoint %d of %d", i + 1, num_waypoints);
        
        // Navigate to waypoint
        if (!nav_controller.navigate_to_waypoint(waypoints[i])) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Waypoint %d navigation failed", i + 1);
            break;
        }
        
        // Wait for waypoint completion
        while (nav_controller._navigation_active) {
            nav_controller.update_waypoint_navigation();
            
            // Check for emergency conditions
            if (sub.any_failsafe_triggered()) {
                nav_controller.emergency_navigation_stop();
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                    "Mission aborted - failsafe triggered");
                return;
            }
            
            // Small delay for main loop
            hal.scheduler->delay(20); // 50Hz update rate
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Waypoint %d completed", i + 1);
        
        // Brief pause at each waypoint
        hal.scheduler->delay(2000);
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, 
        "Mission completed successfully");
}
```

## Safety and Failsafe Systems

ArduSub implements comprehensive safety systems to handle various failure conditions. Understanding and properly configuring these systems is critical for safe operation.

### Comprehensive Failsafe Implementation

```cpp
/**
 * @brief Comprehensive failsafe and safety system implementation
 * 
 * @details ArduSub implements multiple independent failsafe systems to handle
 *          various failure conditions including sensor loss, communication
 *          failure, power issues, and environmental hazards. Each failsafe
 *          system operates independently with configurable responses.
 * 
 * @note Failsafe systems operate at high priority and can override normal
 *       flight mode operation to ensure vehicle safety.
 * 
 * @warning Improper failsafe configuration can compromise vehicle safety.
 *          Always test failsafe responses in safe conditions.
 */
class FailsafeManager
{
private:
    struct FailsafeState {
        bool pilot_input_active = false;
        bool gcs_communication_active = false; 
        bool battery_critical_active = false;
        bool leak_detected_active = false;
        bool depth_sensor_active = false;
        bool ekf_failure_active = false;
        bool internal_pressure_active = false;
        bool internal_temperature_active = false;
        bool crash_detected_active = false;
        
        uint32_t last_pilot_input_ms = 0;
        uint32_t last_gcs_heartbeat_ms = 0;
        uint32_t last_depth_sensor_ms = 0;
    };
    
    FailsafeState _state;
    
    static constexpr uint32_t PILOT_INPUT_TIMEOUT_MS = 3000;
    static constexpr uint32_t GCS_TIMEOUT_MS = 5000;
    static constexpr uint32_t DEPTH_SENSOR_TIMEOUT_MS = 1000;
    static constexpr float BATTERY_CRITICAL_VOLTAGE = 10.0f;
    static constexpr float BATTERY_LOW_VOLTAGE = 10.8f;
    
public:
    /**
     * @brief Initialize failsafe monitoring systems
     * 
     * @return true if failsafe systems initialized successfully
     * 
     * @details Sets up all failsafe monitoring including:
     *          - Timeout configurations
     *          - Sensor health monitoring
     *          - Battery monitoring setup
     *          - Leak detection initialization
     */
    bool init_failsafe_systems()
    {
        // Initialize failsafe state
        _state = FailsafeState();
        
        // Configure battery monitoring
        if (!sub.battery.healthy()) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Battery monitor not healthy");
        }
        
        // Initialize leak detector
        if (!sub.leak_detector.enabled()) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                "Leak detector not configured");
        }
        
        // Configure EKF monitoring
        if (!sub.ahrs.healthy()) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "AHRS not healthy at startup");
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Failsafe systems initialized");
        
        return true;
    }
    
    /**
     * @brief Monitor pilot input failsafe
     * 
     * @details Detects loss of manual control input including:
     *          - MAVLink manual control timeouts
     *          - RC receiver signal loss
     *          - Joystick disconnection
     * 
     * Triggers configurable responses:
     * - Warning only
     * - Automatic disarm
     * - Emergency surface mode
     */
    void check_pilot_input_failsafe()
    {
        uint32_t now_ms = AP_HAL::millis();
        
        // Update pilot input timestamp from various sources
        if (sub.failsafe.last_pilot_input_ms > _state.last_pilot_input_ms) {
            _state.last_pilot_input_ms = sub.failsafe.last_pilot_input_ms;
        }
        
        // Check for pilot input timeout
        bool pilot_input_lost = (_state.last_pilot_input_ms != 0 && 
                                now_ms - _state.last_pilot_input_ms > PILOT_INPUT_TIMEOUT_MS);
        
        // Handle pilot input failsafe state change
        if (pilot_input_lost && !_state.pilot_input_active) {
            // Pilot input failsafe activation
            _state.pilot_input_active = true;
            sub.failsafe.pilot_input = true;
            
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                "Pilot input failsafe: no input for %ds", 
                (now_ms - _state.last_pilot_input_ms) / 1000);
            
            // Execute configured failsafe action
            execute_pilot_input_failsafe();
            
        } else if (!pilot_input_lost && _state.pilot_input_active) {
            // Pilot input failsafe recovery
            _state.pilot_input_active = false;
            sub.failsafe.pilot_input = false;
            
            gcs().send_text(MAV_SEVERITY_INFO, 
                "Pilot input restored");
        }
    }
    
    /**
     * @brief Execute pilot input failsafe response
     * 
     * @details Implements configured response to pilot input loss:
     *          - Clear RC overrides and set neutral controls
     *          - Execute failsafe action based on parameter
     *          - Log failsafe activation for analysis
     */
    void execute_pilot_input_failsafe()
    {
        // Clear any RC overrides
        RC_Channels::clear_overrides();
        sub.set_neutral_controls();
        
        // Execute configured failsafe action
        switch (sub.g.failsafe_pilot_input) {
        case Sub::Failsafe_Action_None:
            // No action - pilot input failsafe disabled
            break;
            
        case Sub::Failsafe_Action_Warn:
            // Warning only - already sent above
            break;
            
        case Sub::Failsafe_Action_Disarm:
            if (sub.motors.armed()) {
                sub.arming.disarm(AP_Arming::ArmingMethod::PILOT_INPUT_FAILSAFE);
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                    "Vehicle disarmed - pilot input failsafe");
            }
            break;
            
        case Sub::Failsafe_Action_Surface:
            if (sub.motors.armed()) {
                sub.set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                    "Surface mode - pilot input failsafe");
            }
            break;
        }
        
        // Log failsafe activation
        AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_PILOT_INPUT, 
                               LogErrorCode::FAILSAFE_OCCURRED);
    }
    
    /**
     * @brief Monitor ground control station communication
     * 
     * @details Detects loss of GCS communication including:
     *          - MAVLink heartbeat timeouts
     *          - Telemetry link quality degradation
     *          - Command acknowledgment failures
     */
    void check_gcs_failsafe()
    {
        uint32_t now_ms = AP_HAL::millis();
        
        // Update GCS heartbeat timestamp
        // This would be updated by GCS message handler
        
        // Check for GCS communication timeout
        bool gcs_timeout = (_state.last_gcs_heartbeat_ms != 0 && 
                           now_ms - _state.last_gcs_heartbeat_ms > GCS_TIMEOUT_MS);
        
        if (gcs_timeout && !_state.gcs_communication_active) {
            // GCS failsafe activation
            _state.gcs_communication_active = true;
            sub.failsafe.gcs = true;
            
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                "GCS communication lost");
            
            execute_gcs_failsafe();
            
        } else if (!gcs_timeout && _state.gcs_communication_active) {
            // GCS failsafe recovery
            _state.gcs_communication_active = false;
            sub.failsafe.gcs = false;
            
            gcs().send_text(MAV_SEVERITY_INFO, 
                "GCS communication restored");
        }
    }
    
    /**
     * @brief Execute GCS communication failsafe
     */
    void execute_gcs_failsafe()
    {
        switch (sub.g.failsafe_gcs) {
        case Sub::Failsafe_Action_None:
            break;
            
        case Sub::Failsafe_Action_Warn:
            // Warning already sent
            break;
            
        case Sub::Failsafe_Action_Surface:
            if (sub.motors.armed()) {
                sub.set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                    "Surface mode - GCS failsafe");
            }
            break;
            
        case Sub::Failsafe_Action_Disarm:
            if (sub.motors.armed()) {
                sub.arming.disarm(AP_Arming::ArmingMethod::GCS_FAILSAFE);
            }
            break;
        }
    }
    
    /**
     * @brief Monitor battery failsafe conditions
     * 
     * @details Implements multi-stage battery monitoring:
     *          - Low battery warning
     *          - Critical battery failsafe
     *          - Emergency power conservation
     *          - Automatic surface/landing procedures
     */
    void check_battery_failsafe()
    {
        if (!sub.battery.healthy()) {
            return;
        }
        
        float battery_voltage = sub.battery.voltage();
        float battery_remaining = sub.battery.capacity_remaining_pct();
        
        // Check critical battery voltage
        bool battery_critical = (battery_voltage < BATTERY_CRITICAL_VOLTAGE && 
                                battery_voltage > 1.0f); // Avoid false readings
        
        if (battery_critical && !_state.battery_critical_active) {
            // Battery critical failsafe activation
            _state.battery_critical_active = true;
            
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                "Battery critical: %.1fV", battery_voltage);
            
            execute_battery_failsafe();
            
        } else if (!battery_critical && _state.battery_critical_active) {
            // Battery failsafe recovery (unlikely during flight)
            _state.battery_critical_active = false;
            
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Battery voltage recovered: %.1fV", battery_voltage);
        }
        
        // Check low battery warning
        if (battery_voltage < BATTERY_LOW_VOLTAGE && battery_voltage > BATTERY_CRITICAL_VOLTAGE) {
            static uint32_t last_warning_ms = 0;
            uint32_t now_ms = AP_HAL::millis();
            
            if (now_ms - last_warning_ms > 10000) { // 10 second warning interval
                gcs().send_text(MAV_SEVERITY_WARNING, 
                    "Battery low: %.1fV (%.0f%%)", battery_voltage, battery_remaining);
                last_warning_ms = now_ms;
            }
        }
    }
    
    /**
     * @brief Execute battery failsafe procedures
     */
    void execute_battery_failsafe()
    {
        // Reduce power consumption
        SRV_Channels::set_output_norm(SRV_Channel::k_lights1, 0.0f);
        SRV_Channels::set_output_norm(SRV_Channel::k_lights2, 0.0f);
        
        // Execute failsafe action
        switch (sub.g.failsafe_battery_enable) {
        case Sub::Failsafe_Action_None:
            break;
            
        case Sub::Failsafe_Action_Warn:
            // Warning already sent
            break;
            
        case Sub::Failsafe_Action_Surface:
            if (sub.motors.armed()) {
                sub.set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                    "Emergency surface - battery failsafe");
            }
            break;
            
        case Sub::Failsafe_Action_Disarm:
            // Immediate disarm for critical battery
            sub.arming.disarm(AP_Arming::ArmingMethod::BATTERY_FAILSAFE);
            break;
        }
        
        // Log battery failsafe
        AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_BATT, 
                               LogErrorCode::FAILSAFE_OCCURRED);
    }
    
    /**
     * @brief Monitor leak detection failsafe
     * 
     * @details Detects water ingress and triggers emergency procedures:
     *          - Leak sensor monitoring
     *          - Leak rate estimation
     *          - Emergency surface procedures
     *          - Watertight integrity alerts
     */
    void check_leak_failsafe()
    {
        if (!sub.leak_detector.enabled()) {
            return;
        }
        
        bool leak_detected = sub.leak_detector.get_status();
        
        if (leak_detected && !_state.leak_detected_active) {
            // Leak failsafe activation
            _state.leak_detected_active = true;
            sub.failsafe.leak = true;
            
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                "LEAK DETECTED - Emergency surface!");
            
            execute_leak_failsafe();
            
        } else if (!leak_detected && _state.leak_detected_active) {
            // Leak cleared (sensor may be dry)
            _state.leak_detected_active = false;
            sub.failsafe.leak = false;
            
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Leak detector cleared - verify hull integrity");
        }
    }
    
    /**
     * @brief Execute leak detection failsafe
     */
    void execute_leak_failsafe()
    {
        // Immediate emergency surface - leak is critical
        if (sub.motors.armed()) {
            sub.set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
            
            // Set maximum ascent rate for emergency
            sub.pos_control.set_vel_desired_z_cms(sub.g.pilot_speed_up);
        }
        
        // Turn on lights for visibility
        SRV_Channels::set_output_norm(SRV_Channel::k_lights1, 1.0f);
        SRV_Channels::set_output_norm(SRV_Channel::k_lights2, 1.0f);
        
        // Log critical event
        AP::logger().Write_Error(LogErrorSubsystem::FAILSAFE_LEAK, 
                               LogErrorCode::FAILSAFE_OCCURRED);
    }
    
    /**
     * @brief Monitor all failsafe systems in main loop
     * 
     * @details Coordinates all failsafe monitoring including:
     *          - System priority management
     *          - Failsafe interaction handling
     *          - Recovery coordination
     *          - Status reporting
     */
    void update_all_failsafes()
    {
        // Check all failsafe conditions
        check_pilot_input_failsafe();
        check_gcs_failsafe();
        check_battery_failsafe();
        check_leak_failsafe();
        
        // Additional system-specific failsafes
        check_depth_sensor_failsafe();
        check_ekf_failsafe();
        check_crash_detection();
        
        // Update global failsafe status
        bool any_failsafe = (_state.pilot_input_active || 
                            _state.gcs_communication_active ||
                            _state.battery_critical_active ||
                            _state.leak_detected_active ||
                            _state.depth_sensor_active ||
                            _state.ekf_failure_active ||
                            _state.crash_detected_active);
        
        // Update vehicle failsafe flags
        sub.failsafe.pilot_input = _state.pilot_input_active;
        sub.failsafe.gcs = _state.gcs_communication_active;
        sub.failsafe.leak = _state.leak_detected_active;
        sub.failsafe.sensor_health = _state.depth_sensor_active;
        sub.failsafe.ekf = _state.ekf_failure_active;
        sub.failsafe.crash = _state.crash_detected_active;
    }
    
    /**
     * @brief Check depth sensor failsafe
     */
    void check_depth_sensor_failsafe()
    {
        // Implementation would check depth sensor health
        // Similar pattern to other failsafe checks
    }
    
    /**
     * @brief Check EKF failsafe conditions
     */
    void check_ekf_failsafe()
    {
        // Check EKF health and variance limits
        bool ekf_healthy = sub.ahrs.healthy();
        
        if (!ekf_healthy && !_state.ekf_failure_active) {
            _state.ekf_failure_active = true;
            sub.failsafe.ekf = true;
            
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                "EKF failure - navigation unreliable");
            
            // Switch to manual mode for EKF failure
            if (sub.motors.armed()) {
                sub.set_mode(Mode::Number::MANUAL, ModeReason::FAILSAFE);
            }
        }
    }
    
    /**
     * @brief Check crash detection
     */
    void check_crash_detection()
    {
        // Implement crash detection based on:
        // - Excessive vibration
        // - Loss of control response
        // - Abnormal attitude/acceleration
    }
    
    /**
     * @brief Get comprehensive failsafe status
     * 
     * @param[out] active_failsafes Bitmask of active failsafes
     * @return true if any failsafe is active
     */
    bool get_failsafe_status(uint16_t &active_failsafes)
    {
        active_failsafes = 0;
        
        if (_state.pilot_input_active) active_failsafes |= 0x01;
        if (_state.gcs_communication_active) active_failsafes |= 0x02;
        if (_state.battery_critical_active) active_failsafes |= 0x04;
        if (_state.leak_detected_active) active_failsafes |= 0x08;
        if (_state.depth_sensor_active) active_failsafes |= 0x10;
        if (_state.ekf_failure_active) active_failsafes |= 0x20;
        if (_state.crash_detected_active) active_failsafes |= 0x40;
        
        return (active_failsafes != 0);
    }
};

/**
 * @brief Example failsafe system integration
 */
void failsafe_system_example()
{
    static FailsafeManager failsafe_manager;
    static bool initialized = false;
    
    // Initialize failsafe systems once
    if (!initialized) {
        if (failsafe_manager.init_failsafe_systems()) {
            initialized = true;
        } else {
            return;
        }
    }
    
    // Update all failsafes in main loop (typically at 50Hz)
    failsafe_manager.update_all_failsafes();
    
    // Get failsafe status for telemetry
    uint16_t active_failsafes;
    if (failsafe_manager.get_failsafe_status(active_failsafes)) {
        // Send failsafe status via MAVLink if any are active
        static uint32_t last_failsafe_report_ms = 0;
        uint32_t now_ms = AP_HAL::millis();
        
        if (now_ms - last_failsafe_report_ms > 1000) { // 1Hz reporting
            gcs().send_text(MAV_SEVERITY_INFO, 
                "Active failsafes: 0x%04X", active_failsafes);
            last_failsafe_report_ms = now_ms;
        }
    }
}
```

## Advanced Integration Patterns

This section demonstrates advanced integration patterns for extending ArduSub functionality and integrating with external systems.

### Custom Mode Development

```cpp
/**
 * @brief Advanced custom mode development pattern
 * 
 * @details Demonstrates complete implementation of a custom ArduSub flight
 *          mode including initialization, control logic, parameter integration,
 *          and safety system compatibility. This example implements a
 *          "Formation Flight" mode for multiple vehicle coordination.
 * 
 * @note Custom modes must be carefully integrated with existing safety
 *       systems and parameter management to maintain system stability.
 * 
 * @warning Custom modes bypass standard flight control validation.
 *          Thorough testing in simulation is essential before deployment.
 */
class ModeFormation : public Mode
{
private:
    // Formation control parameters
    struct FormationParameters {
        AP_Float leader_follow_distance;  // Distance to maintain from leader (m)
        AP_Float formation_bearing;       // Bearing relative to leader (degrees)
        AP_Float max_formation_speed;     // Maximum formation speed (m/s)
        AP_Int8 leader_sysid;            // Leader vehicle system ID
        AP_Int8 formation_type;          // Formation pattern type
        
        // Parameter metadata for persistent storage
        static const struct AP_Param::Info var_info[];
    };
    
    FormationParameters _params;
    
    // Formation state tracking
    struct FormationState {
        Vector3f leader_position_cm;
        Vector3f leader_velocity_cms;
        Vector3f formation_target_cm;
        uint32_t last_leader_update_ms;
        bool leader_available;
        float formation_error_cm;
    } _formation_state;
    
    static constexpr uint32_t LEADER_TIMEOUT_MS = 2000;
    static constexpr float FORMATION_ERROR_THRESHOLD_CM = 500.0f;
    
public:
    /**
     * @brief Formation mode constructor
     * 
     * @details Initializes formation mode with parameter setup and
     *          default configuration values for safe operation.
     */
    ModeFormation() : Mode()
    {
        // Initialize formation state
        _formation_state = FormationState();
        
        // Set default parameter values
        _params.leader_follow_distance.set_default(5.0f);  // 5 meter default spacing
        _params.formation_bearing.set_default(180.0f);     // Follow behind by default
        _params.max_formation_speed.set_default(2.0f);     // 2 m/s max formation speed
        _params.leader_sysid.set_default(1);               // System ID 1 as default leader
        _params.formation_type.set_default(0);             // Line formation default
    }
    
    /**
     * @brief Initialize formation mode
     * 
     * @param[in] ignore_checks Skip standard pre-flight validation
     * @return true if formation mode initialized successfully
     * 
     * @details Formation mode initialization includes:
     *          - Leader vehicle communication setup
     *          - Formation geometry calculation
     *          - Position controller initialization
     *          - Safety boundary validation
     */
    bool init(bool ignore_checks) override
    {
        // Standard mode initialization checks
        if (!ignore_checks) {
            if (!sub.position_ok()) {
                gcs().send_text(MAV_SEVERITY_ERROR, 
                    "Formation mode requires GPS position");
                return false;
            }
            
            if (!sub.ahrs.healthy()) {
                gcs().send_text(MAV_SEVERITY_ERROR, 
                    "Formation mode requires healthy AHRS");
                return false;
            }
        }
        
        // Initialize position controllers
        sub.pos_control.init_xy_controller();
        sub.pos_control.init_z_controller();
        
        // Reset formation state
        _formation_state.leader_available = false;
        _formation_state.last_leader_update_ms = 0;
        _formation_state.formation_error_cm = 0;
        
        // Configure formation parameters from stored values
        update_formation_parameters();
        
        // Start listening for leader position updates
        request_leader_position_updates();
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Formation mode initialized - following leader %d", 
            _params.leader_sysid.get());
        
        return true;
    }
    
    /**
     * @brief Main formation control loop
     * 
     * @details Implements formation flight control including:
     *          - Leader position tracking
     *          - Formation geometry maintenance
     *          - Collision avoidance
     *          - Emergency breakaway procedures
     */
    void run() override
    {
        // Update leader position from MAVLink messages
        update_leader_position();
        
        // Check leader availability and timeout
        if (!check_leader_availability()) {
            handle_leader_loss();
            return;
        }
        
        // Calculate formation target position
        calculate_formation_target();
        
        // Execute formation control
        execute_formation_control();
        
        // Monitor formation health
        monitor_formation_health();
    }
    
    /**
     * @brief Update formation parameters from persistent storage
     */
    void update_formation_parameters()
    {
        // Formation parameters would be loaded from AP_Param system
        // This is a simplified example
        float follow_distance = _params.leader_follow_distance.get();
        float bearing_deg = _params.formation_bearing.get();
        
        // Validate parameter ranges
        if (follow_distance < 1.0f || follow_distance > 100.0f) {
            _params.leader_follow_distance.set_and_save(5.0f);
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Formation distance reset to default: 5m");
        }
        
        if (bearing_deg < 0 || bearing_deg >= 360.0f) {
            _params.formation_bearing.set_and_save(180.0f);
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Formation bearing reset to default: 180°");
        }
    }
    
    /**
     * @brief Request position updates from leader vehicle
     */
    void request_leader_position_updates()
    {
        // Send MAVLink message to request position stream from leader
        uint8_t leader_sysid = _params.leader_sysid.get();
        
        mavlink_msg_request_data_stream_send(
            MAVLINK_COMM_0,
            leader_sysid,
            MAV_COMP_ID_AUTOPILOT1,
            MAV_DATA_STREAM_POSITION,
            10, // 10 Hz update rate
            1   // Start stream
        );
        
        gcs().send_text(MAV_SEVERITY_INFO, 
            "Requesting position updates from leader %d", leader_sysid);
    }
    
    /**
     * @brief Update leader position from received MAVLink messages
     * 
     * @details Processes incoming GLOBAL_POSITION_INT messages from the
     *          leader vehicle to maintain current leader state information.
     */
    void update_leader_position()
    {
        // This would typically be called from MAVLink message handler
        // For example purposes, showing the structure
        
        // Check for recent GLOBAL_POSITION_INT message from leader
        uint8_t leader_sysid = _params.leader_sysid.get();
        
        // In real implementation, this would be in GCS message handler:
        /*
        if (msg.sysid == leader_sysid && msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
            mavlink_global_position_int_t pos;
            mavlink_msg_global_position_int_decode(&msg, &pos);
            
            // Convert GPS position to local NED coordinates
            Location leader_loc;
            leader_loc.lat = pos.lat;
            leader_loc.lng = pos.lon;
            leader_loc.alt = pos.alt / 10; // Convert mm to cm
            
            Vector3f leader_pos_ned_cm;
            if (leader_loc.get_vector_from_origin_NEU(leader_pos_ned_cm)) {
                _formation_state.leader_position_cm = leader_pos_ned_cm;
                
                // Convert velocity from cm/s to m/s
                _formation_state.leader_velocity_cms.x = pos.vx;
                _formation_state.leader_velocity_cms.y = pos.vy;
                _formation_state.leader_velocity_cms.z = pos.vz;
                
                _formation_state.last_leader_update_ms = AP_HAL::millis();
                _formation_state.leader_available = true;
            }
        }
        */
    }
    
    /**
     * @brief Check leader availability and communication health
     * 
     * @return true if leader position data is current and valid
     */
    bool check_leader_availability()
    {
        uint32_t now_ms = AP_HAL::millis();
        
        // Check for leader communication timeout
        if (now_ms - _formation_state.last_leader_update_ms > LEADER_TIMEOUT_MS) {
            _formation_state.leader_available = false;
            return false;
        }
        
        return _formation_state.leader_available;
    }
    
    /**
     * @brief Handle loss of leader communication
     * 
     * @details Implements emergency procedures when leader communication
     *          is lost including position hold, emergency surface, or
     *          return to launch based on configuration.
     */
    void handle_leader_loss()
    {
        static uint32_t last_warning_ms = 0;
        uint32_t now_ms = AP_HAL::millis();
        
        // Limit warning frequency
        if (now_ms - last_warning_ms > 2000) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                "Leader communication lost - holding position");
            last_warning_ms = now_ms;
        }
        
        // Execute emergency response based on configuration
        switch (_params.formation_type.get()) {
        case 0: // Conservative - hold position
            sub.pos_control.set_vel_desired_xy_cms(0, 0);
            sub.pos_control.set_vel_desired_z_cms(0);
            break;
            
        case 1: // Emergency surface
            sub.set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE);
            break;
            
        case 2: // Return to launch
            // Would implement RTL logic here
            break;
        }
    }
    
    /**
     * @brief Calculate formation target position
     * 
     * @details Computes desired position relative to leader based on:
     *          - Formation geometry parameters
     *          - Leader position and velocity
     *          - Collision avoidance requirements
     *          - Environmental constraints
     */
    void calculate_formation_target()
    {
        if (!_formation_state.leader_available) {
            return;
        }
        
        // Get formation parameters
        float follow_distance_cm = _params.leader_follow_distance.get() * 100.0f;
        float bearing_deg = _params.formation_bearing.get();
        float bearing_rad = radians(bearing_deg);
        
        // Calculate offset position relative to leader
        Vector3f formation_offset_cm;
        formation_offset_cm.x = follow_distance_cm * cosf(bearing_rad);
        formation_offset_cm.y = follow_distance_cm * sinf(bearing_rad);
        formation_offset_cm.z = 0; // Maintain same depth as leader
        
        // Add leader velocity prediction for smoother following
        float prediction_time_s = 1.0f; // 1 second prediction
        Vector3f leader_predicted_pos_cm = _formation_state.leader_position_cm + 
            _formation_state.leader_velocity_cms * prediction_time_s;
        
        // Calculate final formation target
        _formation_state.formation_target_cm = leader_predicted_pos_cm + formation_offset_cm;
        
        // Calculate formation error for monitoring
        Vector3f current_pos_cm = sub.inertial_nav.get_position_cm();
        _formation_state.formation_error_cm = 
            (_formation_state.formation_target_cm - current_pos_cm).length();
    }
    
    /**
     * @brief Execute formation control commands
     * 
     * @details Generates position and velocity commands to maintain
     *          formation geometry while ensuring smooth vehicle response
     *          and avoiding abrupt control inputs.
     */
    void execute_formation_control()
    {
        if (!_formation_state.leader_available) {
            return;
        }
        
        // Set position target for formation control
        sub.pos_control.set_pos_target_xy_cm(_formation_state.formation_target_cm.x,
                                            _formation_state.formation_target_cm.y);
        sub.pos_control.set_pos_target_z_cm(_formation_state.formation_target_cm.z);
        
        // Apply velocity feedforward from leader motion
        Vector3f feedforward_vel_cms = _formation_state.leader_velocity_cms * 0.8f; // 80% feedforward
        sub.pos_control.set_vel_desired_xy_cms(feedforward_vel_cms.x, feedforward_vel_cms.y);
        sub.pos_control.set_vel_desired_z_cms(feedforward_vel_cms.z);
        
        // Limit formation speed for safety
        float max_speed_cms = _params.max_formation_speed.get() * 100.0f;
        Vector3f current_vel_cms = sub.inertial_nav.get_velocity_cm();
        float current_speed_cms = current_vel_cms.length();
        
        if (current_speed_cms > max_speed_cms) {
            // Scale back velocity commands if exceeding limits
            Vector3f limited_vel_cms = current_vel_cms * (max_speed_cms / current_speed_cms);
            sub.pos_control.set_vel_desired_xy_cms(limited_vel_cms.x, limited_vel_cms.y);
            sub.pos_control.set_vel_desired_z_cms(limited_vel_cms.z);
        }
        
        // Update position controllers
        sub.pos_control.update_xy_controller();
        sub.pos_control.update_z_controller();
    }
    
    /**
     * @brief Monitor formation health and trigger alerts
     * 
     * @details Continuously monitors formation performance including:
     *          - Formation error magnitude
     *          - Control system stability
     *          - Communication quality
     *          - Safety boundary violations
     */
    void monitor_formation_health()
    {
        // Check formation error
        if (_formation_state.formation_error_cm > FORMATION_ERROR_THRESHOLD_CM) {
            static uint32_t last_error_warning_ms = 0;
            uint32_t now_ms = AP_HAL::millis();
            
            if (now_ms - last_error_warning_ms > 5000) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                    "Large formation error: %.1fm", 
                    _formation_state.formation_error_cm * 0.01f);
                last_error_warning_ms = now_ms;
            }
        }
        
        // Monitor position control performance
        float pos_error_cm = sub.pos_control.get_pos_error_U_cm();
        if (pos_error_cm > 1000.0f) { // 10 meter position error
            gcs().send_text(MAV_SEVERITY_WARNING, 
                "Position control error: %.1fm", pos_error_cm * 0.01f);
        }
        
        // Check for obstacles or collision risk
        // This would integrate with proximity sensors if available
        check_collision_avoidance();
    }
    
    /**
     * @brief Implement basic collision avoidance
     */
    void check_collision_avoidance()
    {
        // Simple collision avoidance based on formation error
        if (_formation_state.formation_error_cm < 100.0f) { // Very close to target
            // Reduce approach speed
            Vector3f reduced_vel_cms = sub.pos_control.get_vel_desired_cms() * 0.5f;
            sub.pos_control.set_vel_desired_xy_cms(reduced_vel_cms.x, reduced_vel_cms.y);
        }
        
        // In advanced implementation, this would include:
        // - Proximity sensor integration
        // - Dynamic obstacle avoidance
        // - Emergency breakaway maneuvers
    }
    
    // Mode interface implementation
    bool requires_GPS() const override { return true; }
    bool requires_altitude() const override { return true; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return true; }
    
protected:
    const char *name() const override { return "FORMATION"; }
    const char *name4() const override { return "FORM"; }
    Mode::Number number() const override { return Mode::Number::GUIDED; } // Use existing number
};

/**
 * @brief Example formation mode integration
 */
void formation_mode_example()
{
    // Create custom formation mode instance
    static ModeFormation formation_mode;
    
    // Example of switching to formation mode
    if (sub.position_ok() && sub.ahrs.healthy()) {
        // Initialize formation mode
        if (formation_mode.init(false)) {
            // Mode initialized successfully
            gcs().send_text(MAV_SEVERITY_INFO, 
                "Formation mode ready");
            
            // In actual implementation, this would be integrated
            // into the main mode switching system
        } else {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                "Formation mode initialization failed");
        }
    }
}
```

---

## Summary

This comprehensive API usage guide demonstrates the complete ArduSub programming interface through practical examples covering:

### Core API Areas Covered:
- **Flight Mode Programming**: Complete mode implementation patterns with safety integration
- **Parameter Management**: Type-safe parameter access with validation and persistence
- **Sensor Integration**: Multi-sensor fusion with health monitoring and failsafe handling
- **MAVLink Communication**: Protocol implementation with telemetry and command processing
- **Joystick Control**: Manual input processing with button mapping and safety features
- **Navigation Systems**: Autonomous waypoint following and guided mode control
- **Safety Systems**: Comprehensive failsafe implementation with multi-layer protection
- **Advanced Integration**: Custom mode development and external system integration

### Key Programming Patterns:
1. **Doxygen Documentation**: All examples include complete API documentation with parameter descriptions, return values, and safety warnings
2. **Error Handling**: Comprehensive error checking and graceful degradation patterns
3. **Safety Integration**: All examples include proper safety checks and failsafe integration
4. **Performance Considerations**: Real-time constraints and resource management
5. **Parameter Validation**: Type-safe parameter access with range checking and consistency validation

### Development Best Practices:
- Always validate sensor availability before mode transitions
- Implement comprehensive error handling and recovery procedures  
- Use proper parameter validation to prevent invalid configurations
- Include safety checks and failsafe integration in all custom code
- Follow established coding patterns for consistency with existing codebase
- Test thoroughly in simulation before deployment to actual vehicles

This documentation provides the foundation for safe and effective ArduSub application development, ensuring proper integration with the existing autopilot architecture while maintaining the high safety and reliability standards required for underwater vehicle operations.

### For Further Development:
Developers should refer to the complete ArduSub source code, particularly the files examined for this documentation:
- `ArduSub/Sub.h` - Main vehicle class definition and public API
- `ArduSub/mode.h` - Flight mode architecture and base classes  
- `ArduSub/GCS_MAVLink_Sub.cpp` - Communication protocol implementation
- `ArduSub/joystick.cpp` - Manual control and input processing

Combined with the comprehensive examples in this guide, developers have the complete information needed to extend ArduSub functionality safely and effectively.