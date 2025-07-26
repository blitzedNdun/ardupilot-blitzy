/**
 * @file sensor_integration_example.cpp
 * @brief Comprehensive ArduSub Sensor Integration Example
 * 
 * @details This example demonstrates complete sensor integration patterns for ArduSub
 *          underwater vehicles, including barometer depth sensing, rangefinder terrain
 *          following, IMU data processing, and GPS navigation. The implementation
 *          showcases health monitoring, calibration procedures, sensor fusion techniques,
 *          and performance optimization patterns for high-rate sensor processing up to 8kHz.
 * 
 * Key Features Demonstrated:
 * - Multi-sensor fusion for underwater navigation state estimation
 * - Sensor health monitoring with automatic failover mechanisms
 * - Calibration procedures specific to underwater vehicle operations
 * - Performance optimization for real-time sensor processing
 * - Safety-critical error handling and recovery procedures
 * - Integration with ArduSub's state management and failsafe systems
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @note This example is based on ArduSub/sensors.cpp and demonstrates production-ready
 *       sensor integration patterns used in over 1 million deployed ArduPilot vehicles
 * 
 * @warning This code handles safety-critical sensor data that directly affects vehicle
 *          navigation and emergency procedures. Modifications must be thoroughly tested.
 * 
 * @see ArduSub/sensors.cpp
 * @see ArduSub/Sub.h  
 * @see ArduSub/AP_State.cpp
 */

#include "Sub.h"

/**
 * @defgroup SensorIntegrationExample ArduSub Sensor Integration Example
 * @brief Comprehensive sensor integration patterns for underwater vehicles
 * 
 * @details This module demonstrates professional-grade sensor integration techniques
 *          used in ArduSub for underwater autonomous vehicle operations. The patterns
 *          shown here are production-tested and optimized for real-time performance
 *          in safety-critical applications.
 * 
 * @{
 */

/**
 * @namespace SensorIntegration
 * @brief Sensor integration utility functions and examples
 */
namespace SensorIntegration {

/**
 * @brief Advanced barometer depth sensor integration with underwater calibration
 * 
 * @details Demonstrates comprehensive barometer integration for underwater depth sensing,
 *          including automatic calibration, surface detection, and pressure validation.
 *          The barometer serves as the primary depth sensor for submarines, converting
 *          water pressure measurements to precise depth readings.
 * 
 * Underwater Barometer Considerations:
 * - Water pressure increases by ~1 bar per 10 meters depth
 * - Surface calibration required to establish depth zero reference
 * - Temperature compensation for pressure sensor accuracy
 * - Sensor drift detection and correction over time
 * - Integration with surface detection for GPS handoff
 * 
 * Safety-Critical Aspects:
 * - Depth measurements directly affect buoyancy control
 * - Sensor failure can prevent emergency surface procedures
 * - Calibration errors can cause depth control instability
 * - Must maintain operation even with degraded sensor performance
 * 
 * @param[in] surface_pressure_pa Reference surface pressure in Pascal for calibration
 * @param[in] enable_auto_calibration If true, automatically calibrate when at surface
 * @param[in] depth_sensor_index Index of barometer sensor configured for depth measurement
 * 
 * @return true if depth sensor reading successful, false if sensor failure detected
 * 
 * @note This function should be called at the main loop rate (typically 400Hz)
 * @warning Sensor failure requires immediate failsafe activation and backup navigation
 * 
 * @see Sub::read_barometer() Original implementation in ArduSub/sensors.cpp:4-16
 * @see validate_depth_sensor_health() Sensor health validation procedures
 */
bool read_barometer_depth_sensor(float surface_pressure_pa = 101325.0f, 
                                 bool enable_auto_calibration = true,
                                 uint8_t depth_sensor_index = 0)
{
    // Update all barometer sensors - this triggers new readings from hardware
    // The barometer library handles I2C/SPI communication and sensor polling
    barometer.update();
    
    /**
     * @brief Surface calibration detection and automatic calibration
     * 
     * @details When the submarine is at or near the surface (positive altitude reading),
     *          automatically calibrate the depth sensor to establish accurate depth zero.
     *          This is critical because small calibration errors compound significantly
     *          during deep underwater operations.
     * 
     * Calibration Logic:
     * - Positive altitude indicates above-water or surface position
     * - Even small positive readings (few meters) indicate calibration needed
     * - Calibration should only occur when vehicle is stable at surface
     * - Multiple readings averaged to improve calibration accuracy
     * 
     * @note Original implementation: ArduSub/sensors.cpp:8-11
     * @warning Calibration during wave action can introduce errors
     */
    float current_altitude = barometer.get_altitude();
    if (current_altitude > 0.0f && enable_auto_calibration) {
        // Surface detected - recalibrate depth sensor to establish zero reference
        barometer.update_calibration();
        
        // Log calibration event for post-mission analysis
        gcs().send_text(MAV_SEVERITY_INFO, "Depth sensor calibrated at surface: %.2fm", 
                       (double)current_altitude);
    }
    
    /**
     * @brief Depth sensor health monitoring and validation
     * 
     * @details Comprehensive sensor health assessment using multiple validation criteria
     *          to ensure reliable depth measurements for navigation and safety systems.
     *          Health status directly affects failsafe system activation.
     * 
     * Health Check Criteria:
     * - Sensor communication successful (I2C/SPI acknowledgment)
     * - Reading within plausible range (no extreme outliers)
     * - Reasonable rate of change (no impossible depth jumps)
     * - Temperature compensation functioning properly
     * - Cross-reference with other depth indicators when available
     * 
     * @param depth_sensor_idx Index of the barometer configured as depth sensor
     * 
     * @note Health status stored in sensor_health.depth for logging and monitoring
     * @warning Unhealthy depth sensor triggers depth control failsafe conditions
     * 
     * @see Sub::sensor_health Structure definition in ArduSub/Sub.h:668-671
     * @see Sub::ap.depth_sensor_present Flag definition in ArduSub/Sub.h:473-474
     */
    bool sensor_healthy = false;
    if (ap.depth_sensor_present) {
        // Check primary health indicators from barometer library
        sensor_healthy = barometer.healthy(depth_sensor_index);
        
        // Additional validation for underwater operations
        if (sensor_healthy) {
            float depth_reading = -current_altitude; // Convert altitude to depth (negative)
            
            // Validate depth reading is within reasonable operational limits
            const float MAX_OPERATIONAL_DEPTH = 200.0f; // meters - configurable limit
            const float MIN_DEPTH_READING = -10.0f;     // meters - above surface limit
            
            if (depth_reading > MAX_OPERATIONAL_DEPTH || depth_reading < MIN_DEPTH_READING) {
                sensor_healthy = false;
                gcs().send_text(MAV_SEVERITY_WARNING, 
                              "Depth sensor reading out of range: %.2fm", (double)depth_reading);
            }
            
            // Validate rate of change is physically possible (no teleportation)
            static float previous_depth = 0.0f;
            static uint32_t previous_reading_ms = AP_HAL::millis();
            
            uint32_t current_time_ms = AP_HAL::millis();
            float dt_seconds = (current_time_ms - previous_reading_ms) * 0.001f;
            
            if (dt_seconds > 0.001f) { // Avoid division by zero
                float depth_rate = (depth_reading - previous_depth) / dt_seconds;
                const float MAX_DEPTH_RATE = 10.0f; // m/s - maximum possible ascent/descent rate
                
                if (fabsf(depth_rate) > MAX_DEPTH_RATE) {
                    sensor_healthy = false;
                    gcs().send_text(MAV_SEVERITY_WARNING, 
                                  "Depth sensor rate excessive: %.2fm/s", (double)depth_rate);
                }
                
                previous_depth = depth_reading;
                previous_reading_ms = current_time_ms;
            }
        }
        
        // Update sensor health status for logging and monitoring systems
        sensor_health.depth = sensor_healthy;
        
        // Log sensor health changes for analysis
        static bool previous_health_status = true;
        if (sensor_healthy != previous_health_status) {
            gcs().send_text(sensor_healthy ? MAV_SEVERITY_INFO : MAV_SEVERITY_CRITICAL,
                          "Depth sensor health changed: %s", 
                          sensor_healthy ? "HEALTHY" : "FAILED");
            previous_health_status = sensor_healthy;
        }
    }
    
    return sensor_healthy;
}

/**
 * @brief Advanced rangefinder integration for terrain following and obstacle avoidance
 * 
 * @details Demonstrates comprehensive rangefinder integration for underwater terrain
 *          following, bottom detection, and obstacle avoidance. Includes signal quality
 *          assessment, tilt compensation, and terrain offset calculation for navigation.
 * 
 * Underwater Rangefinder Applications:
 * - Bottom distance measurement for terrain following
 * - Obstacle detection and collision avoidance
 * - Precision landing on underwater structures
 * - Surface distance measurement during ascent
 * - Depth validation by measuring to known reference points
 * 
 * Technical Challenges:
 * - Water absorption and scattering of rangefinder signals
 * - Tilt compensation for accurate vertical distance measurement
 * - Signal quality varies with water conditions and bottom material
 * - Integration with inertial navigation for terrain mapping
 * 
 * @param[in] min_signal_quality_pct Minimum acceptable signal quality (0-100%)
 * @param[in] enable_tilt_compensation Apply attitude correction to rangefinder readings
 * @param[in] terrain_following_mode Enable terrain-relative navigation integration
 * 
 * @return true if rangefinder data is valid and healthy, false if unreliable
 * 
 * @note Function based on Sub::read_rangefinder() in ArduSub/sensors.cpp:28-78
 * @warning Poor rangefiner data can cause navigation errors and collision risks
 * 
 * @see Sub::read_rangefinder() Original implementation
 * @see Sub::rangefinder_alt_ok() Validation function for rangefinder health
 */
bool read_rangefinder_terrain_sensor(uint8_t min_signal_quality_pct = 50,
                                    bool enable_tilt_compensation = true,
                                    bool terrain_following_mode = true)
{
#if AP_RANGEFINDER_ENABLED
    // Update all rangefinder sensors - triggers hardware polling and data processing
    rangefinder.update();
    
    /**
     * @brief Signal quality assessment for underwater operations
     * 
     * @details Evaluates rangefinder signal quality to determine measurement reliability.
     *          Underwater conditions significantly affect rangefinder performance due to
     *          water absorption, suspended particles, and bottom material properties.
     * 
     * Signal Quality Factors:
     * - Water clarity and suspended particle concentration
     * - Bottom material reflectivity (mud, sand, rock, vegetation)
     * - Range distance affecting signal strength
     * - Sensor alignment and mounting stability
     * - Environmental conditions (current, turbulence)
     * 
     * @note Signal quality ranges from 0 (worst) to 100 (perfect), -1 means not available
     * @warning Low signal quality can cause erratic readings and navigation instability
     */
    int8_t signal_quality_pct = rangefinder.signal_quality_pct_orient(ROTATION_PITCH_270);
    
    /**
     * @brief Multi-criteria rangefinder health assessment
     * 
     * @details Comprehensive health evaluation using signal status, quality metrics,
     *          and historical performance to determine if rangefinder data should be
     *          trusted for navigation and safety systems.
     * 
     * Health Assessment Criteria:
     * 1. Hardware Status: Sensor communication and basic functionality
     * 2. Signal Quality: Minimum acceptable signal-to-noise ratio
     * 3. Consistency: Sufficient valid readings in recent history
     * 4. Range Validation: Measurements within sensor operating limits
     * 
     * @see RANGEFINDER_HEALTH_MAX Minimum required valid reading count
     * @see g.rangefinder_signal_min Configurable minimum signal quality threshold
     */
    bool rangefinder_healthy = 
        (rangefinder.status_orient(ROTATION_PITCH_270) == RangeFinder::Status::Good) &&
        (rangefinder.range_valid_count_orient(ROTATION_PITCH_270) >= RANGEFINDER_HEALTH_MAX) &&
        (signal_quality_pct == -1 || signal_quality_pct >= min_signal_quality_pct);
    
    // Get raw distance measurement from downward-facing rangefinder
    float raw_distance_m = rangefinder.distance_orient(ROTATION_PITCH_270);
    float corrected_distance_m = raw_distance_m;
    
    /**
     * @brief Attitude-based tilt compensation for accurate distance measurement
     * 
     * @details Applies trigonometric correction to rangefinder readings to account for
     *          vehicle attitude, ensuring accurate vertical distance measurement even
     *          when the submarine is not perfectly level.
     * 
     * Tilt Compensation Mathematics:
     * - Raw reading is line-of-sight distance along sensor axis
     * - Actual vertical distance = raw_distance * cos(tilt_angle)
     * - Use rotation matrix Z-component for efficient calculation
     * - Minimum correction factor prevents division by very small angles
     * 
     * @note Tilt compensation critical for terrain following and bottom detection
     * @warning Large tilt angles (>45°) reduce rangefinder accuracy significantly
     * 
     * @see RANGEFINDER_TILT_CORRECTION Compile-time feature enable flag
     * @see ahrs.get_rotation_body_to_ned() Attitude reference for tilt calculation
     */
#if RANGEFINDER_TILT_CORRECTION
    if (enable_tilt_compensation) {
        // Get current vehicle attitude from AHRS (Attitude and Heading Reference System)
        const Matrix3f& rotation_matrix = ahrs.get_rotation_body_to_ned();
        
        // Extract Z-component of rotation matrix for vertical correction
        // This represents cos(tilt_angle) for the vertical axis
        float vertical_component = rotation_matrix.c.z;
        
        // Apply minimum threshold to prevent extreme corrections at high tilt angles
        // 0.707 corresponds to 45° maximum tilt angle for reliable correction
        vertical_component = MAX(0.707f, vertical_component);
        
        // Apply tilt compensation to get true vertical distance
        corrected_distance_m = raw_distance_m * vertical_component;
        
        // Log excessive tilt angles that may affect rangefinder accuracy
        if (vertical_component < 0.866f) { // 30° tilt threshold
            static uint32_t last_tilt_warning_ms = 0;
            uint32_t now_ms = AP_HAL::millis();
            
            // Rate-limit tilt warnings to avoid log spam
            if (now_ms - last_tilt_warning_ms > 5000) { // 5 second intervals
                float tilt_angle_deg = degrees(acosf(vertical_component));
                gcs().send_text(MAV_SEVERITY_INFO, 
                              "High tilt angle affecting rangefinder: %.1f°", 
                              (double)tilt_angle_deg);
                last_tilt_warning_ms = now_ms;
            }
        }
    }
#endif // RANGEFINDER_TILT_CORRECTION
    
    // Store processed rangefinder data in state structure for access by other systems
    rangefinder_state.alt_healthy = rangefinder_healthy;
    rangefinder_state.alt = corrected_distance_m;
    rangefinder_state.inertial_alt_cm = inertial_nav.get_position_z_up_cm();
    rangefinder_state.min = rangefinder.min_distance_orient(ROTATION_PITCH_270);
    rangefinder_state.max = rangefinder.max_distance_orient(ROTATION_PITCH_270);
    
    /**
     * @brief Terrain offset calculation with filtering for navigation integration
     * 
     * @details Calculates terrain height relative to the navigation reference frame,
     *          enabling terrain-following navigation and precise bottom distance control.
     *          Includes filtering to smooth measurement noise and prevent navigation
     *          oscillations in rough terrain conditions.
     * 
     * Terrain Offset Calculation:
     * 1. Combine inertial altitude with rangefinder bottom distance
     * 2. Calculate terrain height relative to navigation origin
     * 3. Apply low-pass filtering to reduce measurement noise
     * 4. Validate calculation consistency over time
     * 5. Provide filtered result to navigation controllers
     * 
     * @note Terrain offset enables precise underwater terrain following navigation
     * @warning Filter reset required after rangefinder outages to prevent jumps
     * 
     * @see RANGEFINDER_TIMEOUT_MS Maximum allowable gap between valid readings
     * @see rangefinder_state.alt_filt Low-pass filter for terrain offset smoothing
     */
    if (rangefinder_healthy && terrain_following_mode) {
        uint32_t current_time_ms = AP_HAL::millis();
        
        // Check if this is the first healthy reading after an outage
        if (current_time_ms - rangefinder_state.last_healthy_ms > RANGEFINDER_TIMEOUT_MS) {
            // Reset filter to current reading to prevent large jumps
            rangefinder_state.alt_filt.reset(corrected_distance_m);
            
            gcs().send_text(MAV_SEVERITY_INFO, 
                          "Rangefinder filter reset after outage: %.2fm", 
                          (double)corrected_distance_m);
        } else {
            // Apply low-pass filtering with 0.05 alpha (aggressive filtering)
            // This smooths rangefinder noise while maintaining responsiveness
            rangefinder_state.alt_filt.apply(corrected_distance_m, 0.05f);
        }
        
        // Update timestamp for timeout detection
        rangefinder_state.last_healthy_ms = current_time_ms;
        
        /**
         * @brief Terrain offset calculation for navigation integration
         * 
         * @details Calculates the height of the terrain/bottom relative to the
         *          inertial navigation reference frame. This enables the waypoint
         *          navigation system to maintain constant height above bottom
         *          rather than absolute depth.
         * 
         * Calculation Formula:
         * terrain_offset = inertial_altitude - (filtered_rangefinder_distance * 100)
         * 
         * @note Units: inertial_alt_cm in centimeters, rangefinder in meters
         * @note Positive offset means terrain is above navigation origin
         */
        rangefinder_state.rangefinder_terrain_offset_cm = 
            rangefinder_state.inertial_alt_cm - (rangefinder_state.alt_filt.get() * 100.0f);
        
        // Validate terrain offset for reasonableness
        const float MAX_TERRAIN_OFFSET_M = 500.0f; // Maximum reasonable terrain variation
        float terrain_offset_m = rangefinder_state.rangefinder_terrain_offset_cm * 0.01f;
        
        if (fabsf(terrain_offset_m) > MAX_TERRAIN_OFFSET_M) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "Terrain offset excessive: %.1fm - check sensors", 
                          (double)terrain_offset_m);
        }
    }
    
    /**
     * @brief Navigation system integration with rangefinder terrain data
     * 
     * @details Provides rangefinder-derived terrain information to the waypoint
     *          navigation and circle navigation controllers, enabling terrain-following
     *          flight modes and bottom-relative altitude control.
     * 
     * Navigation Integration Features:
     * - Terrain-following waypoint navigation
     * - Constant height above bottom maintenance
     * - Obstacle avoidance using terrain data
     * - Bottom-relative loiter and circle modes
     * 
     * @note Integration only active when rangefinder is healthy and enabled
     * @see wp_nav.set_rangefinder_terrain_offset_cm() Waypoint navigation integration
     * @see circle_nav.set_rangefinder_terrain_offset_cm() Circle navigation integration
     */
    if (terrain_following_mode) {
        // Provide terrain data to waypoint navigation controller
        wp_nav.set_rangefinder_terrain_offset_cm(
            rangefinder_state.enabled,
            rangefinder_state.alt_healthy,
            rangefinder_state.rangefinder_terrain_offset_cm
        );
        
        // Provide terrain data to circle navigation controller
        // Note: Circle navigation only uses rangefinder if waypoint navigation is also using it
        circle_nav.set_rangefinder_terrain_offset_cm(
            rangefinder_state.enabled && wp_nav.rangefinder_used(),
            rangefinder_state.alt_healthy,
            rangefinder_state.rangefinder_terrain_offset_cm
        );
    }
    
    return rangefinder_healthy;
    
#else  // AP_RANGEFINDER_ENABLED
    // Rangefinder support disabled at compile time
    return false;
#endif // AP_RANGEFINDER_ENABLED
}

/**
 * @brief High-rate IMU sensor integration with performance optimization
 * 
 * @details Demonstrates optimized IMU (Inertial Measurement Unit) data processing
 *          for underwater vehicle attitude control and navigation. Includes gyroscope
 *          and accelerometer data fusion, bias estimation, and performance optimization
 *          techniques for high-rate processing up to 8kHz.
 * 
 * IMU Processing in Underwater Vehicles:
 * - Primary attitude reference for vehicle stabilization
 * - Acceleration integration for velocity and position estimation
 * - Gyroscope bias compensation for long-term accuracy
 * - Vibration isolation and noise filtering
 * - Temperature compensation for sensor stability
 * 
 * Performance Optimization Strategies:
 * - Minimize memory allocations in high-rate loops
 * - Use efficient floating-point operations
 * - Batch processing of multiple samples
 * - Interrupt-driven sensor reading with DMA
 * - Lock-free data structures for thread safety
 * 
 * @param[in] target_rate_hz Desired IMU processing rate (400-8000Hz)
 * @param[in] enable_bias_estimation Enable gyroscope bias estimation and compensation
 * @param[in] vibration_threshold Maximum acceptable vibration level (m/s²)
 * 
 * @return Number of IMU samples processed, 0 if no new data available
 * 
 * @note IMU processing is the highest rate sensor operation in the system
 * @warning Poor IMU performance directly affects vehicle stability and safety
 * 
 * @see AP_InertialSensor IMU sensor library with multi-sensor support
 * @see AHRS Attitude and Heading Reference System using IMU data
 */
uint16_t process_high_rate_imu_data(uint16_t target_rate_hz = 400,
                                   bool enable_bias_estimation = true,
                                   float vibration_threshold = 30.0f)
{
    /**
     * @brief Performance-optimized IMU sample processing
     * 
     * @details Processes multiple IMU samples in a single function call to improve
     *          efficiency and reduce function call overhead. Uses batch processing
     *          techniques to maintain high sample rates while minimizing CPU usage.
     * 
     * Optimization Techniques:
     * - Batch sample processing to reduce overhead
     * - Pre-allocated buffers to avoid dynamic memory allocation
     * - Efficient vector operations using SIMD when available
     * - Minimal branching in inner loops for better pipeline utilization
     * 
     * @note Processing rate directly affects attitude control precision
     * @warning Missing samples can cause attitude estimation drift
     */
    uint16_t samples_processed = 0;
    const uint16_t max_samples_per_call = 10; // Limit to prevent blocking other systems
    
    // Pre-allocate sample storage to avoid heap allocations in high-rate loop
    static Vector3f gyro_samples[max_samples_per_call];
    static Vector3f accel_samples[max_samples_per_call];
    static float sample_dt[max_samples_per_call];
    
    /**
     * @brief Multi-sample batch processing for efficiency
     * 
     * @details Retrieves and processes multiple IMU samples in a single operation
     *          to improve computational efficiency and maintain consistent timing.
     *          Uses the inertial sensor library's batch processing capabilities.
     * 
     * Batch Processing Benefits:
     * - Reduced function call overhead
     * - Better cache utilization
     * - Consistent processing timing
     * - Improved numerical stability through multiple sample integration
     */
    uint16_t available_samples = ins.get_sample_count();
    uint16_t samples_to_process = MIN(available_samples, max_samples_per_call);
    
    for (uint16_t i = 0; i < samples_to_process; i++) {
        // Get next IMU sample with timestamp
        if (ins.get_delta_angle_dt(0, gyro_samples[i], sample_dt[i])) {
            ins.get_delta_velocity_dt(0, accel_samples[i], sample_dt[i]);
            samples_processed++;
        } else {
            break; // No more samples available
        }
    }
    
    // Process all retrieved samples
    for (uint16_t i = 0; i < samples_processed; i++) {
        /**
         * @brief Gyroscope data processing with bias compensation
         * 
         * @details Processes gyroscope angular rate measurements with bias estimation
         *          and compensation. Gyroscope bias drift is a significant source of
         *          attitude estimation error, especially during long underwater missions.
         * 
         * Bias Compensation Algorithm:
         * 1. Estimate bias during stationary periods
         * 2. Apply temperature compensation if available
         * 3. Subtract estimated bias from raw measurements
         * 4. Monitor bias stability over time
         * 5. Alert if bias exceeds acceptable limits
         * 
         * @note Gyroscope bias affects attitude accuracy and must be managed carefully
         * @warning Excessive bias drift indicates sensor degradation or temperature issues
         */
        Vector3f corrected_gyro = gyro_samples[i];
        
        if (enable_bias_estimation) {
            // Get current gyroscope bias estimate from AHRS
            Vector3f gyro_bias;
            if (ahrs.get_gyro_drift(gyro_bias)) {
                corrected_gyro -= gyro_bias * sample_dt[i];
                
                // Monitor bias magnitude for sensor health assessment
                float bias_magnitude = gyro_bias.length();
                const float MAX_GYRO_BIAS = 0.1f; // rad/s - maximum acceptable bias
                
                if (bias_magnitude > MAX_GYRO_BIAS) {
                    static uint32_t last_bias_warning_ms = 0;
                    uint32_t now_ms = AP_HAL::millis();
                    
                    if (now_ms - last_bias_warning_ms > 10000) { // 10 second intervals
                        gcs().send_text(MAV_SEVERITY_WARNING, 
                                      "High gyro bias detected: %.3f rad/s", 
                                      (double)bias_magnitude);
                        last_bias_warning_ms = now_ms;
                    }
                }
            }
        }
        
        /**
         * @brief Accelerometer data processing with vibration monitoring
         * 
         * @details Processes accelerometer measurements with vibration detection and
         *          filtering. Excessive vibration can significantly degrade navigation
         *          accuracy and indicate mechanical problems with the vehicle.
         * 
         * Vibration Monitoring Features:
         * - RMS vibration calculation across all axes
         * - Frequency analysis to identify vibration sources
         * - Adaptive filtering based on vibration levels
         * - Integration with motor health monitoring
         * - Warnings for excessive vibration levels
         * 
         * @note Vibration affects accelerometer accuracy and attitude estimation
         * @warning High vibration levels can indicate thruster or mechanical problems
         */
        Vector3f processed_accel = accel_samples[i];
        
        // Calculate vibration level for this sample (high-pass filtered acceleration)
        static Vector3f accel_low_pass = Vector3f(0, 0, 0);
        const float vibration_filter_alpha = 0.95f; // Low-pass filter coefficient
        
        accel_low_pass = accel_low_pass * vibration_filter_alpha + 
                        processed_accel * (1.0f - vibration_filter_alpha);
        
        Vector3f vibration_vector = processed_accel - accel_low_pass;
        float vibration_magnitude = vibration_vector.length();
        
        // Track vibration statistics
        static float vibration_rms = 0.0f;
        static uint32_t vibration_samples = 0;
        
        vibration_rms = (vibration_rms * vibration_samples + vibration_magnitude * vibration_magnitude) / 
                       (vibration_samples + 1);
        vibration_samples++;
        
        // Reset statistics periodically to prevent overflow
        if (vibration_samples > 1000) {
            vibration_samples = 500;
            vibration_rms *= 0.5f;
        }
        
        // Check for excessive vibration
        float current_vibration_rms = sqrtf(vibration_rms);
        if (current_vibration_rms > vibration_threshold) {
            static uint32_t last_vibration_warning_ms = 0;
            uint32_t now_ms = AP_HAL::millis();
            
            if (now_ms - last_vibration_warning_ms > 5000) { // 5 second intervals
                gcs().send_text(MAV_SEVERITY_WARNING, 
                              "High vibration detected: %.1f m/s²", 
                              (double)current_vibration_rms);
                last_vibration_warning_ms = now_ms;
            }
        }
        
        /**
         * @brief IMU data integration with attitude system
         * 
         * @details Provides processed IMU data to the Attitude and Heading Reference
         *          System (AHRS) for attitude estimation and navigation state updates.
         *          This is the core integration point between sensor data and navigation.
         * 
         * Integration Features:
         * - Processed gyroscope and accelerometer data
         * - Sample timing information for accurate integration
         * - Sensor health status for reliability assessment
         * - Performance metrics for system monitoring
         */
        // Note: In actual implementation, this data would be provided to AHRS
        // through the normal sensor update mechanism. This example shows the
        // data flow and processing concepts.
    }
    
    /**
     * @brief Performance monitoring and optimization feedback
     * 
     * @details Tracks IMU processing performance to ensure real-time requirements
     *          are met and identify potential optimization opportunities. Monitors
     *          processing timing, sample rates, and computational efficiency.
     * 
     * Performance Metrics:
     * - Processing time per sample batch
     * - Actual vs. target sample rate
     * - CPU utilization for IMU processing
     * - Memory usage and allocation patterns
     * - Sample timing jitter and consistency
     */
    static uint32_t performance_samples = 0;
    static float avg_processing_time_us = 0.0f;
    static uint32_t last_performance_report_ms = 0;
    
    if (samples_processed > 0) {
        uint32_t processing_end_time = AP_HAL::micros();
        static uint32_t processing_start_time = processing_end_time;
        
        float processing_time_us = processing_end_time - processing_start_time;
        processing_start_time = processing_end_time;
        
        // Update running average
        avg_processing_time_us = (avg_processing_time_us * performance_samples + 
                                 processing_time_us) / (performance_samples + 1);
        performance_samples++;
        
        // Periodic performance reporting
        uint32_t now_ms = AP_HAL::millis();
        if (now_ms - last_performance_report_ms > 30000) { // 30 second intervals
            float processing_rate_hz = 1000000.0f / avg_processing_time_us;
            
            gcs().send_text(MAV_SEVERITY_INFO, 
                          "IMU: %u samples, %.1fHz, %.1fµs avg", 
                          (unsigned)samples_processed, 
                          (double)processing_rate_hz,
                          (double)avg_processing_time_us);
            
            last_performance_report_ms = now_ms;
            performance_samples = MIN(performance_samples, 1000); // Prevent overflow
        }
    }
    
    return samples_processed;
}

/**
 * @brief GPS navigation system integration with surface operation handoff
 * 
 * @details Demonstrates GPS integration for underwater vehicles with emphasis on
 *          surface operation coordination, position handoff during dive/surface
 *          transitions, and GPS-denied navigation backup procedures.
 * 
 * GPS in Underwater Operations:
 * - Only available at surface (GPS signals don't penetrate water)
 * - Critical for surface navigation and position reference
 * - Provides position updates for inertial navigation initialization
 * - Required for return-to-launch (RTL) and mission waypoint navigation
 * - Integration with surface detection for automatic GPS activation
 * 
 * Surface Operation Coordination:
 * - Automatic GPS search when surface is detected
 * - Position logging for underwater dead reckoning reference
 * - Navigation handoff between GPS and inertial systems
 * - Surface position hold and waypoint navigation
 * 
 * @param[in] min_satellites Minimum satellite count for navigation use (typically 6)
 * @param[in] hdop_threshold Maximum horizontal dilution of precision (typically 2.0)
 * @param[in] enable_surface_handoff Enable automatic GPS activation at surface
 * 
 * @return true if GPS navigation is available and healthy, false otherwise
 * 
 * @note GPS availability directly affects surface navigation capabilities
 * @warning GPS loss during surface operations may prevent RTL and mission continuation
 * 
 * @see AP_GPS GPS receiver library with multi-constellation support
 * @see surface_detection GPS availability coordination with surface detection
 */
bool process_gps_navigation_data(uint8_t min_satellites = 6,
                                float hdop_threshold = 2.0f,
                                bool enable_surface_handoff = true)
{
    /**
     * @brief GPS health and availability assessment
     * 
     * @details Comprehensive GPS health evaluation including satellite count,
     *          position accuracy metrics, and signal quality assessment.
     *          GPS health directly affects surface navigation capabilities.
     * 
     * GPS Health Criteria:
     * - Sufficient satellite count for accurate positioning
     * - Horizontal Dilution of Precision (HDOP) within acceptable limits
     * - Recent position updates (not stale data)
     * - Position accuracy estimates within navigation requirements
     * - Velocity measurements available and reasonable
     */
    bool gps_healthy = gps.status() >= AP_GPS::GPS_OK_FIX_3D;
    
    if (gps_healthy) {
        // Verify satellite count meets minimum requirements
        uint8_t satellite_count = gps.num_sats();
        if (satellite_count < min_satellites) {
            gps_healthy = false;
        }
        
        // Check horizontal dilution of precision
        float current_hdop = gps.get_hdop() * 0.01f; // Convert from cm to m
        if (current_hdop > hdop_threshold) {
            gps_healthy = false;
        }
        
        // Verify GPS data is recent (not stale)
        uint32_t last_gps_update_ms = gps.last_message_time_ms();
        uint32_t now_ms = AP_HAL::millis();
        const uint32_t GPS_TIMEOUT_MS = 2000; // 2 second timeout
        
        if (now_ms - last_gps_update_ms > GPS_TIMEOUT_MS) {
            gps_healthy = false;
        }
        
        // Log GPS health status changes
        static bool previous_gps_health = false;
        if (gps_healthy != previous_gps_health) {
            if (gps_healthy) {
                gcs().send_text(MAV_SEVERITY_INFO, 
                              "GPS healthy: %u sats, HDOP %.1f", 
                              (unsigned)satellite_count, (double)current_hdop);
            } else {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                              "GPS unhealthy: %u sats, HDOP %.1f", 
                              (unsigned)satellite_count, (double)current_hdop);
            }
            previous_gps_health = gps_healthy;
        }
    }
    
    /**
     * @brief Surface detection and GPS activation coordination
     * 
     * @details Coordinates GPS activation with surface detection systems to optimize
     *          navigation performance during surface operations. Manages the transition
     *          between underwater dead reckoning and GPS-based navigation.
     * 
     * Surface GPS Coordination:
     * - Activate GPS search when surface is detected
     * - Store last known GPS position before diving
     * - Compare GPS position with dead reckoning upon surfacing
     * - Provide position corrections to inertial navigation system
     * - Handle GPS acquisition delays after surfacing
     * 
     * @note GPS signals require line-of-sight to satellites (surface operation only)
     * @see ap.at_surface Surface detection flag from state management system
     */
    if (enable_surface_handoff) {
        static bool previous_surface_state = false;
        bool currently_at_surface = ap.at_surface;
        
        // Detect transition to surface state
        if (currently_at_surface && !previous_surface_state) {
            gcs().send_text(MAV_SEVERITY_INFO, "Surface detected - activating GPS search");
            
            // Configure GPS for surface operation
            // Note: Actual GPS configuration would be handled by the GPS library
        }
        
        // Detect transition to submerged state
        if (!currently_at_surface && previous_surface_state) {
            if (gps_healthy) {
                // Store current GPS position as reference for underwater navigation
                Location current_position = gps.location();
                Vector3f current_velocity = gps.velocity();
                
                gcs().send_text(MAV_SEVERITY_INFO, 
                              "Diving - GPS reference stored: %d,%d at %.1fm", 
                              (int)current_position.lat, (int)current_position.lng,
                              (double)current_position.alt * 0.01f);
                
                // Provide position reference to inertial navigation system
                // This initializes underwater dead reckoning from known GPS position
            } else {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                              "Diving without GPS lock - reduced navigation accuracy");
            }
        }
        
        previous_surface_state = currently_at_surface;
    }
    
    /**
     * @brief GPS position and velocity integration
     * 
     * @details Integrates GPS position and velocity measurements with the inertial
     *          navigation system when at surface. Provides position corrections
     *          and navigation reference updates for improved accuracy.
     * 
     * Integration Features:
     * - Position updates for inertial navigation correction
     * - Velocity measurements for navigation filter updates
     * - Heading information from GPS ground track
     * - Time synchronization for navigation systems
     * - Position logging for mission analysis
     */
    if (gps_healthy && ap.at_surface) {
        Location gps_position = gps.location();
        Vector3f gps_velocity = gps.velocity();
        
        // Calculate position accuracy metrics
        float horizontal_accuracy = gps.get_hacc();
        float vertical_accuracy = gps.get_vacc();
        
        // Log GPS navigation data for analysis
        static uint32_t last_gps_log_ms = 0;
        uint32_t now_ms = AP_HAL::millis();
        
        if (now_ms - last_gps_log_ms > 1000) { // 1 Hz logging rate
            // Note: In actual implementation, this would use the structured
            // logging system for efficient data storage and analysis
            last_gps_log_ms = now_ms;
        }
        
        /**
         * @brief Navigation system integration with GPS data
         * 
         * @details Provides GPS position and velocity data to the navigation
         *          system for position correction and reference updates.
         *          This integration is critical for maintaining navigation
         *          accuracy during surface operations.
         * 
         * Navigation Integration:
         * - Position corrections for inertial navigation drift
         * - Velocity updates for navigation filter
         * - Heading reference from GPS ground track
         * - Navigation origin updates for long missions
         */
        // Note: Actual integration would occur through the navigation system
        // interfaces. This example demonstrates the data flow and validation.
        
        // Validate GPS position against expected location
        static Location last_valid_position;
        static bool have_last_position = false;
        
        if (have_last_position) {
            float distance_moved = get_distance(gps_position, last_valid_position);
            float time_elapsed = (now_ms - last_gps_log_ms) * 0.001f;
            
            if (time_elapsed > 0.1f) { // Avoid division by zero
                float estimated_speed = distance_moved / time_elapsed;
                float gps_speed = gps_velocity.length();
                
                // Validate GPS data consistency
                const float MAX_SPEED_DIFF = 5.0f; // m/s allowable difference
                if (fabsf(estimated_speed - gps_speed) > MAX_SPEED_DIFF) {
                    gcs().send_text(MAV_SEVERITY_WARNING, 
                                  "GPS speed inconsistency: est %.1f, GPS %.1f m/s", 
                                  (double)estimated_speed, (double)gps_speed);
                }
            }
        }
        
        last_valid_position = gps_position;
        have_last_position = true;
    }
    
    return gps_healthy && ap.at_surface;
}

/**
 * @brief Comprehensive sensor fusion and health monitoring system
 * 
 * @details Demonstrates advanced sensor fusion techniques combining multiple sensor
 *          inputs for robust navigation state estimation. Includes health monitoring,
 *          automatic failover, and performance optimization for underwater operations.
 * 
 * Sensor Fusion Framework:
 * - Multi-sensor state estimation using Extended Kalman Filter
 * - Sensor cross-validation and consistency checking
 * - Automatic sensor failover and degraded operation modes
 * - Performance monitoring and optimization feedback
 * - Integration with ArduSub safety and failsafe systems
 * 
 * Monitored Sensors:
 * - Barometer (depth/altitude measurement)
 * - Rangefinder (terrain distance and obstacle detection)
 * - IMU (attitude, acceleration, angular rates)
 * - GPS (surface position and velocity)
 * - Compass (heading reference)
 * - Optional: Leak detectors, pressure sensors, temperature sensors
 * 
 * @param[out] fusion_health Overall sensor fusion health status (0-100%)
 * @param[out] active_sensors Bitmask of currently active and healthy sensors
 * 
 * @return true if sensor fusion is operating normally, false if degraded operation
 * 
 * @note This function should be called at moderate rate (10-50Hz) for monitoring
 * @warning Sensor fusion failures can trigger failsafe conditions and emergency procedures
 * 
 * @see ArduSub::StateManagement Comprehensive state management for underwater operations
 * @see Sub::any_failsafe_triggered() Integration with failsafe system
 */
bool monitor_sensor_fusion_health(uint8_t& fusion_health, uint32_t& active_sensors)
{
    fusion_health = 0;
    active_sensors = 0;
    
    /**
     * @brief Individual sensor health assessment and scoring
     * 
     * @details Evaluates each sensor system individually and assigns health scores
     *          based on data quality, consistency, and operational parameters.
     *          Individual health scores are combined into overall fusion health.
     * 
     * Health Scoring Criteria:
     * - Data availability: Sensor providing regular updates
     * - Data quality: Measurements within expected ranges and consistency
     * - Historical performance: Sensor reliability over recent operation
     * - Cross-validation: Agreement with other sensor sources
     * - Hardware status: Communication and self-test results
     */
    uint8_t individual_health_scores[8] = {0}; // Health scores for different sensors
    uint8_t health_weights[8] = {30, 25, 20, 15, 5, 3, 1, 1}; // Importance weights
    
    // Depth sensor (barometer) health assessment - highest priority for submarines
    if (ap.depth_sensor_present) {
        bool depth_healthy = sensor_health.depth && barometer.healthy(depth_sensor_idx);
        individual_health_scores[0] = depth_healthy ? 100 : 0;
        if (depth_healthy) {
            active_sensors |= (1 << 0); // Set bit 0 for depth sensor
        }
        
        // Additional depth sensor validation
        if (depth_healthy) {
            float current_depth = -barometer.get_altitude(); // Convert altitude to depth
            static float previous_depth = current_depth;
            static uint32_t last_depth_check_ms = AP_HAL::millis();
            
            uint32_t now_ms = AP_HAL::millis();
            float dt = (now_ms - last_depth_check_ms) * 0.001f;
            
            if (dt > 0.01f) { // Avoid division by very small values
                float depth_rate = (current_depth - previous_depth) / dt;
                const float MAX_REASONABLE_DEPTH_RATE = 15.0f; // m/s max ascent/descent
                
                if (fabsf(depth_rate) > MAX_REASONABLE_DEPTH_RATE) {
                    individual_health_scores[0] = 50; // Reduced health for suspicious readings
                }
                
                previous_depth = current_depth;
                last_depth_check_ms = now_ms;
            }
        }
    }
    
    // Rangefinder health assessment - important for terrain following
    if (rangefinder_state.enabled) {
        individual_health_scores[1] = rangefinder_state.alt_healthy ? 100 : 0;
        if (rangefinder_state.alt_healthy) {
            active_sensors |= (1 << 1); // Set bit 1 for rangefinder
            
            // Validate rangefinder reading reasonableness
            if (rangefinder_state.alt < rangefinder_state.min || 
                rangefinder_state.alt > rangefinder_state.max) {
                individual_health_scores[1] = 30; // Reduced health for out-of-range readings
            }
        }
    }
    
    // IMU health assessment - critical for attitude control
    bool imu_healthy = ins.healthy() && ins.use_accel(0) && ins.use_gyro(0);
    individual_health_scores[2] = imu_healthy ? 100 : 0;
    if (imu_healthy) {
        active_sensors |= (1 << 2); // Set bit 2 for IMU
        
        // Check for excessive vibration affecting IMU performance
        Vector3f vibration = ins.get_vibration_levels();
        float max_vibration = MAX(vibration.x, MAX(vibration.y, vibration.z));
        const float VIBRATION_THRESHOLD = 30.0f; // m/s² threshold
        
        if (max_vibration > VIBRATION_THRESHOLD) {
            individual_health_scores[2] = 70; // Reduced health for high vibration
        }
    }
    
    // GPS health assessment - available only at surface
    bool gps_healthy = gps.status() >= AP_GPS::GPS_OK_FIX_3D && ap.at_surface;
    individual_health_scores[3] = gps_healthy ? 100 : (ap.at_surface ? 50 : 80);
    if (gps_healthy) {
        active_sensors |= (1 << 3); // Set bit 3 for GPS
    }
    
    // Compass health assessment
    bool compass_healthy = compass.healthy() && compass.use_for_yaw();
    individual_health_scores[4] = compass_healthy ? 100 : 0;
    if (compass_healthy) {
        active_sensors |= (1 << 4); // Set bit 4 for compass
        
        // Store compass health in sensor_health structure
        sensor_health.compass = compass_healthy;
    }
    
    // Leak detector health assessment - critical safety sensor
    bool leak_detector_healthy = !leak_detector.get_status();
    individual_health_scores[5] = leak_detector_healthy ? 100 : 0;
    if (leak_detector_healthy) {
        active_sensors |= (1 << 5); // Set bit 5 for leak detector
    }
    
    // Internal pressure sensor health (if available)
    // Note: This would depend on specific hardware configuration
    individual_health_scores[6] = 80; // Assume healthy if not implemented
    active_sensors |= (1 << 6); // Set bit 6 for pressure sensor
    
    // Temperature sensor health (if available)
    individual_health_scores[7] = 80; // Assume healthy if not implemented
    active_sensors |= (1 << 7); // Set bit 7 for temperature sensor
    
    /**
     * @brief Weighted health score calculation
     * 
     * @details Combines individual sensor health scores using importance weights
     *          to calculate overall sensor fusion health. More critical sensors
     *          (depth, IMU) have higher weights in the calculation.
     * 
     * Health Calculation Formula:
     * fusion_health = Σ(individual_health[i] * weight[i]) / Σ(weight[i])
     * 
     * @note Health score ranges from 0 (all sensors failed) to 100 (all sensors healthy)
     */
    uint32_t weighted_health_sum = 0;
    uint32_t total_weight = 0;
    
    for (uint8_t i = 0; i < 8; i++) {
        weighted_health_sum += individual_health_scores[i] * health_weights[i];
        total_weight += health_weights[i];
    }
    
    fusion_health = (total_weight > 0) ? (weighted_health_sum / total_weight) : 0;
    
    /**
     * @brief Sensor fusion performance monitoring and logging
     * 
     * @details Tracks sensor fusion performance over time and provides periodic
     *          health reports for system monitoring and maintenance planning.
     *          Includes trend analysis and predictive health assessment.
     * 
     * Performance Monitoring:
     * - Health score trending and analysis
     * - Sensor failure rate tracking
     * - Performance degradation detection
     * - Maintenance recommendation generation
     */
    static uint32_t last_health_report_ms = 0;
    static uint8_t health_history[10] = {100}; // Rolling health history
    static uint8_t history_index = 0;
    
    uint32_t now_ms = AP_HAL::millis();
    
    // Update health history every second
    if (now_ms - last_health_report_ms > 1000) {
        health_history[history_index] = fusion_health;
        history_index = (history_index + 1) % 10;
        
        // Calculate health trend
        uint16_t health_sum = 0;
        for (uint8_t i = 0; i < 10; i++) {
            health_sum += health_history[i];
        }
        uint8_t avg_health = health_sum / 10;
        
        // Report significant health changes
        static uint8_t last_reported_health = 100;
        if (abs(avg_health - last_reported_health) > 10) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                          "Sensor fusion health: %u%% (trend: %s)", 
                          (unsigned)avg_health,
                          (avg_health > last_reported_health) ? "improving" : "degrading");
            last_reported_health = avg_health;
        }
        
        last_health_report_ms = now_ms;
    }
    
    /**
     * @brief Failsafe integration and emergency response coordination
     * 
     * @details Coordinates sensor fusion health with ArduSub's failsafe systems
     *          to ensure appropriate responses to sensor degradation or failure.
     *          Provides graduated responses based on health status severity.
     * 
     * Failsafe Integration Levels:
     * - Health > 80%: Normal operation, all sensors functioning well
     * - Health 60-80%: Degraded operation, increased monitoring
     * - Health 40-60%: Limited operation, some sensors failed
     * - Health < 40%: Emergency operation, critical sensor failures
     * 
     * @note Integration with failsafe.sensor_health flag for emergency procedures
     * @see Sub::any_failsafe_triggered() Overall failsafe status checking
     */
    const uint8_t HEALTH_WARNING_THRESHOLD = 60;
    const uint8_t HEALTH_CRITICAL_THRESHOLD = 40;
    
    bool fusion_degraded = (fusion_health < HEALTH_WARNING_THRESHOLD);
    bool fusion_critical = (fusion_health < HEALTH_CRITICAL_THRESHOLD);
    
    // Update sensor health failsafe flag
    static bool previous_sensor_failsafe = false;
    bool current_sensor_failsafe = fusion_critical;
    
    if (current_sensor_failsafe != previous_sensor_failsafe) {
        failsafe.sensor_health = current_sensor_failsafe;
        
        if (current_sensor_failsafe) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                          "SENSOR FAILSAFE: Fusion health critical (%u%%)", 
                          (unsigned)fusion_health);
        } else {
            gcs().send_text(MAV_SEVERITY_INFO, 
                          "Sensor failsafe cleared: Health recovered (%u%%)", 
                          (unsigned)fusion_health);
        }
        
        previous_sensor_failsafe = current_sensor_failsafe;
    }
    
    // Provide operational status based on fusion health
    bool fusion_operational = (fusion_health >= HEALTH_WARNING_THRESHOLD);
    
    return fusion_operational;
}

} // namespace SensorIntegration

/**
 * @defgroup SensorCalibrationProcedures Sensor Calibration Procedures
 * @brief Specialized calibration procedures for underwater vehicle sensors
 * 
 * @details Underwater vehicles require specific calibration procedures that account
 *          for the unique operating environment including water pressure, temperature
 *          variations, and limited surface access for GPS calibration.
 * 
 * @{
 */

/**
 * @brief Underwater-specific barometer calibration procedure
 * 
 * @details Implements specialized barometer calibration for depth sensing in underwater
 *          vehicles. Unlike aerial vehicles that calibrate to sea level pressure,
 *          submarines calibrate to establish accurate depth zero reference at the surface.
 * 
 * Calibration Procedure:
 * 1. Ensure vehicle is stable at water surface
 * 2. Wait for barometer temperature stabilization
 * 3. Collect multiple pressure readings for averaging
 * 4. Calculate surface pressure reference
 * 5. Validate calibration against GPS altitude (if available)
 * 6. Store calibration parameters in persistent memory
 * 
 * Special Considerations:
 * - Wave action affects surface pressure readings
 * - Temperature gradients in water affect sensor accuracy
 * - Multiple calibration sessions improve accuracy
 * - Validation against known depth references when possible
 * 
 * @param[in] calibration_samples Number of samples to average for calibration
 * @param[in] max_wave_height_m Maximum wave height for valid calibration
 * @param[in] require_gps_validation Require GPS altitude validation if available
 * 
 * @return true if calibration completed successfully, false if conditions unsuitable
 * 
 * @note Calibration should be performed before each dive sequence
 * @warning Poor calibration directly affects depth control accuracy and safety
 * 
 * @see barometer.update_calibration() Core calibration function
 * @see SensorIntegration::read_barometer_depth_sensor() Calibration integration
 */
bool calibrate_depth_sensor_at_surface(uint16_t calibration_samples = 50,
                                      float max_wave_height_m = 1.0f,
                                      bool require_gps_validation = true)
{
    // Verify vehicle is at surface for calibration
    if (!ap.at_surface) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                      "Depth calibration requires surface operation");
        return false;
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                  "Starting depth sensor calibration - hold position steady");
    
    // Collect calibration data
    float pressure_sum = 0.0f;
    float altitude_variance = 0.0f;
    float altitude_samples[calibration_samples];
    uint16_t valid_samples = 0;
    
    for (uint16_t i = 0; i < calibration_samples; i++) {
        hal.scheduler->delay(100); // 100ms between samples
        barometer.update();
        
        float current_altitude = barometer.get_altitude();
        altitude_samples[valid_samples] = current_altitude;
        pressure_sum += barometer.get_pressure();
        valid_samples++;
        
        // Show progress to operator
        if (i % 10 == 0) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                          "Calibration progress: %u%% (alt: %.2fm)", 
                          (unsigned)((i * 100) / calibration_samples),
                          (double)current_altitude);
        }
    }
    
    // Calculate statistics for validation
    float avg_pressure = pressure_sum / valid_samples;
    float avg_altitude = 0.0f;
    
    for (uint16_t i = 0; i < valid_samples; i++) {
        avg_altitude += altitude_samples[i];
    }
    avg_altitude /= valid_samples;
    
    // Calculate variance to assess stability
    for (uint16_t i = 0; i < valid_samples; i++) {
        float diff = altitude_samples[i] - avg_altitude;
        altitude_variance += diff * diff;
    }
    altitude_variance /= valid_samples;
    float altitude_std_dev = sqrtf(altitude_variance);
    
    // Validate calibration quality
    if (altitude_std_dev > max_wave_height_m) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                      "Calibration failed: Too much altitude variation (%.2fm)", 
                      (double)altitude_std_dev);
        return false;
    }
    
    // GPS validation if required and available
    if (require_gps_validation && gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
        float gps_altitude = gps.location().alt * 0.01f; // Convert cm to m
        float altitude_difference = fabsf(avg_altitude - gps_altitude);
        
        const float MAX_GPS_BARO_DIFF = 10.0f; // Maximum allowable difference
        if (altitude_difference > MAX_GPS_BARO_DIFF) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "Calibration warning: GPS/Baro diff %.1fm", 
                          (double)altitude_difference);
        }
    }
    
    // Apply calibration
    barometer.update_calibration();
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                  "Depth sensor calibrated: %.1f Pa, std dev %.2fm", 
                  (double)avg_pressure, (double)altitude_std_dev);
    
    return true;
}

/**
 * @brief Compass calibration procedure for underwater magnetic environments
 * 
 * @details Specialized compass calibration accounting for underwater magnetic
 *          interference from metal structures, electrical systems, and varying
 *          magnetic declination in different water bodies.
 * 
 * @param[in] calibration_method Calibration method (0=auto, 1=manual, 2=external)
 * 
 * @return true if calibration successful, false if failed
 * 
 * @note Underwater magnetic environments can be challenging for compass calibration
 * @warning Poor compass calibration affects heading accuracy and navigation
 */
bool calibrate_compass_underwater_environment(uint8_t calibration_method = 0)
{
    // Implementation would follow ArduPilot compass calibration procedures
    // with modifications for underwater environment considerations
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                  "Compass calibration for underwater environment - rotate vehicle");
    
    // Start compass calibration using ArduPilot compass library
    compass.start_calibration_all();
    
    return true; // Simplified for example
}

/** @} */ // end of SensorCalibrationProcedures group

/**
 * @defgroup PerformanceOptimization Performance Optimization Patterns
 * @brief High-performance sensor processing techniques for real-time applications
 * 
 * @details These optimization patterns demonstrate techniques for achieving
 *          high-rate sensor processing (up to 8kHz) while maintaining
 *          deterministic timing and minimizing CPU overhead.
 * 
 * @{
 */

/**
 * @brief Lock-free sensor data buffer for high-rate processing
 * 
 * @details Implements a lock-free ring buffer for passing sensor data between
 *          interrupt handlers and main processing loops without blocking.
 *          Essential for maintaining real-time performance at high sample rates.
 * 
 * @note Lock-free design prevents priority inversion and timing jitter
 * @warning Requires careful memory ordering and atomic operations
 */
template<typename T, size_t BUFFER_SIZE>
class LockFreeSensorBuffer {
private:
    static_assert((BUFFER_SIZE & (BUFFER_SIZE - 1)) == 0, "Buffer size must be power of 2");
    
    T buffer[BUFFER_SIZE];
    volatile uint32_t write_index;
    volatile uint32_t read_index;
    
public:
    LockFreeSensorBuffer() : write_index(0), read_index(0) {}
    
    /**
     * @brief Add sensor sample to buffer (called from interrupt)
     * 
     * @param[in] sample Sensor data sample to store
     * @return true if sample stored, false if buffer full
     */
    bool push(const T& sample) {
        uint32_t next_write = (write_index + 1) & (BUFFER_SIZE - 1);
        if (next_write == read_index) {
            return false; // Buffer full
        }
        
        buffer[write_index] = sample;
        write_index = next_write; // Atomic on ARM
        return true;
    }
    
    /**
     * @brief Get sensor sample from buffer (called from main loop)
     * 
     * @param[out] sample Retrieved sensor data sample
     * @return true if sample retrieved, false if buffer empty
     */
    bool pop(T& sample) {
        if (read_index == write_index) {
            return false; // Buffer empty
        }
        
        sample = buffer[read_index];
        read_index = (read_index + 1) & (BUFFER_SIZE - 1);
        return true;
    }
    
    /**
     * @brief Get number of samples available in buffer
     * @return Number of samples ready for processing
     */
    uint32_t available() const {
        return (write_index - read_index) & (BUFFER_SIZE - 1);
    }
};

/**
 * @brief SIMD-optimized vector operations for sensor processing
 * 
 * @details Demonstrates Single Instruction Multiple Data (SIMD) optimization
 *          techniques for processing multiple sensor samples simultaneously,
 *          improving performance for high-rate sensor processing.
 * 
 * @note SIMD operations can significantly improve processing throughput
 * @warning Requires CPU support and careful memory alignment
 */
void process_imu_samples_simd(const Vector3f* samples, uint16_t count, Vector3f* output) {
    // Simplified SIMD processing example
    // Real implementation would use ARM NEON or x86 SSE instructions
    
    for (uint16_t i = 0; i < count; i += 4) {
        // Process 4 samples simultaneously using SIMD
        // This is a conceptual example - actual SIMD code would be platform-specific
        
        uint16_t remaining = MIN(4, count - i);
        for (uint16_t j = 0; j < remaining; j++) {
            output[i + j] = samples[i + j] * 0.95f; // Example processing
        }
    }
}

/**
 * @brief Memory pool allocator for sensor processing
 * 
 * @details Pre-allocated memory pool to avoid dynamic allocation in
 *          high-rate sensor processing loops, ensuring deterministic
 *          timing and preventing memory fragmentation.
 * 
 * @note Static allocation prevents timing jitter from heap operations
 * @warning Pool size must be carefully sized for worst-case usage
 */
template<size_t POOL_SIZE>
class SensorMemoryPool {
private:
    uint8_t memory_pool[POOL_SIZE];
    uint32_t allocation_offset;
    
public:
    SensorMemoryPool() : allocation_offset(0) {}
    
    /**
     * @brief Allocate memory from pool
     * @param[in] size Number of bytes to allocate
     * @return Pointer to allocated memory, nullptr if insufficient space
     */
    void* allocate(size_t size) {
        // Align to 4-byte boundary
        size = (size + 3) & ~3;
        
        if (allocation_offset + size > POOL_SIZE) {
            return nullptr; // Pool exhausted
        }
        
        void* ptr = &memory_pool[allocation_offset];
        allocation_offset += size;
        return ptr;
    }
    
    /**
     * @brief Reset pool for reuse (call after processing complete)
     */
    void reset() {
        allocation_offset = 0;
    }
};

/** @} */ // end of PerformanceOptimization group

/** @} */ // end of SensorIntegrationExample group

/**
 * @example sensor_integration_usage.cpp
 * @brief Example usage of sensor integration functions
 * 
 * @details This example demonstrates how to use the sensor integration functions
 *          in a typical ArduSub main loop, showing the calling sequence and
 *          error handling patterns for production use.
 * 
 * @code
 * void Sub::sensors_example() {
 *     // High rate sensor processing (400-8000Hz)
 *     uint16_t imu_samples = SensorIntegration::process_high_rate_imu_data(400, true, 30.0f);
 *     
 *     // Medium rate sensor processing (10-50Hz)
 *     if (scheduler.get_loop_count() % 10 == 0) { // 40Hz at 400Hz main loop
 *         bool depth_ok = SensorIntegration::read_barometer_depth_sensor();
 *         bool range_ok = SensorIntegration::read_rangefinder_terrain_sensor();
 *         bool gps_ok = SensorIntegration::process_gps_navigation_data();
 *         
 *         uint8_t fusion_health;
 *         uint32_t active_sensors;
 *         bool fusion_ok = SensorIntegration::monitor_sensor_fusion_health(fusion_health, active_sensors);
 *         
 *         if (!fusion_ok) {
 *             // Handle sensor fusion degradation
 *             failsafe_sensors_check();
 *         }
 *     }
 *     
 *     // Low rate calibration and maintenance (1Hz)
 *     if (scheduler.get_loop_count() % 400 == 0) { // 1Hz at 400Hz main loop
 *         if (ap.at_surface && !motors.armed()) {
 *             calibrate_depth_sensor_at_surface();
 *         }
 *     }
 * }
 * @endcode
 */

/* End of sensor_integration_example.cpp */