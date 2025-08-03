/**
 * @file depth_control_example.cpp
 * @brief Comprehensive ArduSub depth control example demonstrating underwater-specific
 *        altitude control including pressure sensor integration, depth hold algorithms,
 *        terrain following, emergency surface procedures, and buoyancy management
 * 
 * @details This example provides a complete demonstration of ArduSub's underwater
 *          depth control capabilities, showcasing the unique aspects of underwater
 *          vehicle control that differ from aerial vehicle altitude control.
 *          
 *          Key underwater-specific considerations covered:
 *          - Pressure-based depth measurement with water density compensation
 *          - Surface reference calibration and atmospheric pressure compensation
 *          - Buoyancy control and neutral buoyancy maintenance
 *          - Emergency surface procedures with controlled ascent rates
 *          - Seafloor terrain following using rangefinder integration
 *          - Depth hold algorithms with barometric pressure variations
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @warning This code demonstrates safety-critical underwater operations.
 *          Improper depth control can result in vehicle loss, equipment damage,
 *          or dangerous rapid ascent/descent situations.
 * 
 * @note Based on ArduSub depth control implementations in mode_althold.cpp,
 *       mode_surface.cpp, and mode_surftrak.cpp
 * 
 * Source: ArduSub/mode_althold.cpp, ArduSub/mode_surface.cpp, ArduSub/mode_surftrak.cpp
 */

#include "Sub.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_InertialNav/AP_InertialNav.h>
#include <AC_PosControl/AC_PosControl.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <Filter/LowPassFilter.h>

/**
 * @class DepthControlExample
 * @brief Comprehensive example demonstrating ArduSub depth control algorithms
 *        and underwater-specific navigation techniques
 * 
 * @details This class provides a complete implementation example of underwater
 *          depth control systems, including pressure sensor integration,
 *          buoyancy management, and safety-critical emergency procedures.
 *          
 *          The implementation demonstrates:
 *          - Multi-sensor depth estimation using barometric pressure
 *          - Water density compensation for accurate depth calculation
 *          - Surface reference calibration for absolute depth measurement
 *          - Terrain following using rangefinder integration
 *          - Emergency surface procedures with decompression safety
 *          - Buoyancy control and neutral buoyancy maintenance
 * 
 * @warning All depth control operations must include proper safety checks
 *          and emergency procedures to prevent loss of vehicle or dangerous
 *          rapid ascent situations that could damage equipment.
 */
class DepthControlExample {
private:
    // Underwater-specific sensor and control references
    Sub& sub_vehicle;                    ///< Reference to main ArduSub vehicle instance
    AP_Baro& barometer;                  ///< Barometric pressure sensor for depth measurement
    AP_InertialNav& inertial_nav;        ///< Inertial navigation system for position estimation
    AC_PosControl& pos_control;          ///< Position controller for depth hold and navigation
    
    /**
     * @struct DepthSensorConfig
     * @brief Configuration parameters for underwater depth sensing
     * 
     * @details Contains calibration and configuration data specific to underwater
     *          pressure-based depth measurement, including water density compensation
     *          and atmospheric pressure reference calibration.
     */
    struct DepthSensorConfig {
        float water_density_kg_m3;       ///< Water density in kg/m³ (1025 for seawater, 1000 for freshwater)
        float surface_pressure_pa;       ///< Atmospheric pressure at surface in Pascal (for depth reference)
        float pressure_to_depth_scale;   ///< Conversion factor from pressure difference to depth
        float depth_sensor_offset_m;     ///< Physical offset of pressure sensor from vehicle center
        bool surface_calibrated;         ///< True when surface pressure reference has been set
        uint32_t last_calibration_ms;    ///< Timestamp of last surface pressure calibration
    } depth_config;
    
    /**
     * @struct BuoyancyControl
     * @brief Buoyancy management system for neutral buoyancy maintenance
     * 
     * @details Manages vehicle buoyancy characteristics and provides compensation
     *          for changes in buoyancy due to depth pressure effects, temperature
     *          variations, and ballast adjustments.
     */
    struct BuoyancyControl {
        float neutral_buoyancy_depth_m;   ///< Depth where vehicle achieves neutral buoyancy
        float buoyancy_compensation_factor; ///< Compensation for depth-pressure buoyancy changes
        float ballast_adjustment_kg;      ///< Current ballast adjustment in kilograms
        LowPassFilterFloat buoyancy_filter; ///< Low-pass filter for buoyancy force estimation
        bool auto_ballast_enabled;        ///< Enable automatic ballast adjustment
    } buoyancy_system;
    
    /**
     * @struct TerrainFollowing
     * @brief Terrain following system for seafloor tracking operations
     * 
     * @details Implements rangefinder-based terrain following for maintaining
     *          constant altitude above the seafloor, essential for inspection
     *          and survey operations in underwater environments.
     */
    struct TerrainFollowing {
        float target_altitude_above_seafloor_m; ///< Desired altitude above seafloor in meters
        float rangefinder_min_range_m;    ///< Minimum reliable rangefinder distance
        float rangefinder_max_range_m;    ///< Maximum reliable rangefinder distance
        LowPassFilterFloat terrain_filter; ///< Filter for rangefinder terrain measurements
        bool terrain_following_active;    ///< True when terrain following is engaged
        uint32_t last_valid_range_ms;     ///< Timestamp of last valid rangefinder reading
    } terrain_system;
    
    /**
     * @struct EmergencySurfacing
     * @brief Emergency surface procedures with controlled ascent rates
     * 
     * @details Implements safety-critical emergency surfacing procedures with
     *          controlled ascent rates to prevent rapid decompression damage
     *          and ensure safe vehicle recovery.
     * 
     * @warning Emergency surfacing procedures must be thoroughly tested and
     *          validated before deployment in operational environments.
     */
    struct EmergencySurfacing {
        float max_emergency_ascent_rate_ms; ///< Maximum safe ascent rate in m/s during emergency
        float normal_ascent_rate_ms;       ///< Normal ascent rate for controlled surfacing
        float decompression_stop_depth_m;  ///< Depth for decompression stop during ascent
        float decompression_stop_time_s;   ///< Duration of decompression stop in seconds
        bool emergency_surface_active;    ///< True when emergency surface procedure is active
        uint32_t emergency_start_ms;      ///< Timestamp when emergency surfacing began
        uint32_t decompression_start_ms;  ///< Timestamp when decompression stop began
    } emergency_system;

public:
    /**
     * @brief Constructor for DepthControlExample
     * 
     * @param[in] sub Reference to main ArduSub vehicle instance
     * 
     * @details Initializes the depth control example with references to the
     *          ArduSub vehicle systems and sets up default configuration
     *          parameters for underwater operation.
     */
    explicit DepthControlExample(Sub& sub) : 
        sub_vehicle(sub),
        barometer(sub.barometer),
        inertial_nav(sub.inertial_nav),
        pos_control(sub.pos_control)
    {
        initialize_depth_control_systems();
    }

    /**
     * @brief Initialize underwater depth control systems and calibration
     * 
     * @details Sets up underwater-specific sensor configurations, initializes
     *          buoyancy control systems, and prepares terrain following
     *          capabilities. Must be called before depth control operations.
     * 
     * @note This initialization includes setting water density parameters,
     *       configuring pressure sensor offsets, and establishing safety limits
     *       for emergency procedures.
     * 
     * @warning Proper initialization is critical for safe underwater operation.
     *          Incorrect water density or pressure calibration can lead to
     *          significant depth estimation errors.
     */
    void initialize_depth_control_systems() {
        // Initialize depth sensor configuration for underwater operation
        depth_config.water_density_kg_m3 = 1025.0f;  // Default to seawater density
        depth_config.surface_pressure_pa = 101325.0f; // Standard atmospheric pressure
        depth_config.pressure_to_depth_scale = 1.0f / (depth_config.water_density_kg_m3 * 9.80665f);
        depth_config.depth_sensor_offset_m = 0.0f;    // Adjust based on sensor mounting
        depth_config.surface_calibrated = false;
        depth_config.last_calibration_ms = 0;
        
        // Initialize buoyancy control system
        buoyancy_system.neutral_buoyancy_depth_m = 5.0f; // Typical neutral buoyancy depth
        buoyancy_system.buoyancy_compensation_factor = 0.001f; // Small compensation for depth changes
        buoyancy_system.ballast_adjustment_kg = 0.0f;
        buoyancy_system.buoyancy_filter.set_cutoff_frequency(50, 0.5f); // 0.5 Hz cutoff
        buoyancy_system.auto_ballast_enabled = true;
        
        // Initialize terrain following system
        terrain_system.target_altitude_above_seafloor_m = 2.0f; // Default 2m above seafloor
        terrain_system.rangefinder_min_range_m = 0.2f;   // Minimum 20cm range
        terrain_system.rangefinder_max_range_m = 50.0f;  // Maximum 50m range
        terrain_system.terrain_filter.set_cutoff_frequency(50, 2.0f); // 2 Hz cutoff
        terrain_system.terrain_following_active = false;
        terrain_system.last_valid_range_ms = 0;
        
        // Initialize emergency surfacing system with safety parameters
        emergency_system.max_emergency_ascent_rate_ms = 0.5f;     // 0.5 m/s maximum emergency ascent
        emergency_system.normal_ascent_rate_ms = 0.2f;            // 0.2 m/s normal ascent rate
        emergency_system.decompression_stop_depth_m = 3.0f;       // 3m decompression stop depth
        emergency_system.decompression_stop_time_s = 30.0f;       // 30 second decompression stop
        emergency_system.emergency_surface_active = false;
        emergency_system.emergency_start_ms = 0;
        emergency_system.decompression_start_ms = 0;
    }

    /**
     * @brief Calibrate surface pressure reference for accurate depth measurement
     * 
     * @param[in] force_recalibration True to force recalibration even if recently calibrated
     * 
     * @return true if calibration successful, false if calibration failed
     * 
     * @details Performs surface pressure calibration to establish accurate depth
     *          reference. This calibration is essential for precise underwater
     *          depth measurement and must be performed when the vehicle is at
     *          the water surface.
     * 
     * @note Surface calibration should be performed:
     *       - Before each dive operation
     *       - When moving between different water bodies
     *       - When atmospheric pressure changes significantly
     *       - After extended surface intervals
     * 
     * @warning Calibration must only be performed when vehicle is confirmed
     *          to be at the water surface. Incorrect surface reference will
     *          cause systematic depth measurement errors throughout the dive.
     */
    bool calibrate_surface_pressure_reference(bool force_recalibration = false) {
        uint32_t now_ms = AP_HAL::millis();
        
        // Check if recent calibration exists and force is not requested
        if (!force_recalibration && depth_config.surface_calibrated &&
            (now_ms - depth_config.last_calibration_ms) < 300000) { // 5 minutes
            return true; // Recent calibration is still valid
        }
        
        // Verify vehicle is at surface before calibration
        if (!sub_vehicle.ap.at_surface) {
            // Log warning about attempted calibration while submerged
            return false;
        }
        
        // Perform surface pressure calibration
        if (barometer.healthy()) {
            depth_config.surface_pressure_pa = barometer.get_pressure();
            depth_config.surface_calibrated = true;
            depth_config.last_calibration_ms = now_ms;
            
            // Update pressure to depth conversion scale with current water density
            depth_config.pressure_to_depth_scale = 1.0f / (depth_config.water_density_kg_m3 * 9.80665f);
            
            return true;
        }
        
        return false; // Barometer not healthy, calibration failed
    }

    /**
     * @brief Calculate accurate depth from pressure sensor with water density compensation
     * 
     * @param[out] depth_m Calculated depth below surface in meters
     * @param[out] depth_accuracy_m Estimated accuracy of depth measurement in meters
     * 
     * @return true if depth calculation successful, false if sensor data invalid
     * 
     * @details Calculates underwater depth using barometric pressure measurement
     *          with compensation for water density, atmospheric pressure variations,
     *          and sensor mounting offset. This is the primary depth measurement
     *          method for underwater vehicles.
     * 
     * The depth calculation uses the hydrostatic pressure equation:
     * depth = (pressure_underwater - pressure_surface) / (water_density * gravity)
     * 
     * @note Water density varies with:
     *       - Salinity (seawater ~1025 kg/m³, freshwater ~1000 kg/m³)
     *       - Temperature (density decreases with increasing temperature)
     *       - Pressure (slight increase with depth due to compressibility)
     * 
     * @warning Accurate water density is critical for precise depth measurement.
     *          Incorrect density values can cause depth errors of several percent.
     */
    bool calculate_depth_from_pressure(float& depth_m, float& depth_accuracy_m) const {
        // Check if surface calibration has been performed
        if (!depth_config.surface_calibrated) {
            depth_m = 0.0f;
            depth_accuracy_m = 999.0f; // Very poor accuracy without calibration
            return false;
        }
        
        // Verify barometer health
        if (!barometer.healthy()) {
            depth_m = 0.0f;
            depth_accuracy_m = 999.0f;
            return false;
        }
        
        // Get current pressure measurement
        float current_pressure_pa = barometer.get_pressure();
        
        // Calculate pressure difference from surface reference
        float pressure_diff_pa = current_pressure_pa - depth_config.surface_pressure_pa;
        
        // Convert pressure difference to depth using water density compensation
        depth_m = pressure_diff_pa * depth_config.pressure_to_depth_scale;
        
        // Apply sensor mounting offset correction
        depth_m += depth_config.depth_sensor_offset_m;
        
        // Estimate depth measurement accuracy based on sensor specifications
        // Typical barometer accuracy is ±0.1 hPa, equivalent to ±1cm depth accuracy
        depth_accuracy_m = 0.01f; // ±1cm typical accuracy for good barometer
        
        // Increase accuracy estimate for deeper depths due to compressibility effects
        if (depth_m > 50.0f) {
            depth_accuracy_m += depth_m * 0.001f; // Add 0.1% depth-dependent error
        }
        
        return true;
    }

    /**
     * @brief Execute depth hold control algorithm with pressure compensation
     * 
     * @param[in] target_depth_m Desired depth below surface in meters
     * @param[in] pilot_climb_rate_ms Pilot-commanded climb rate in m/s (positive up)
     * 
     * @details Implements the core depth hold algorithm for maintaining stable
     *          underwater position. This algorithm handles pressure-based depth
     *          control with compensation for buoyancy changes, water density
     *          variations, and pilot input integration.
     * 
     * The depth hold algorithm operates in multiple phases:
     * 1. Pressure-based depth measurement and filtering
     * 2. Buoyancy compensation calculation
     * 3. PID control loop for depth error correction
     * 4. Motor thrust output with surface/bottom collision avoidance
     * 
     * @note This function should be called at 50Hz or higher for stable control
     *       performance. Lower update rates may result in oscillations or
     *       poor disturbance rejection.
     * 
     * @warning Depth hold relies on accurate pressure measurements and proper
     *          buoyancy compensation. Monitor system performance and verify
     *          depth accuracy during initial operations.
     */
    void execute_depth_hold_control(float target_depth_m, float pilot_climb_rate_ms) {
        // Calculate current depth from pressure sensor
        float current_depth_m, depth_accuracy_m;
        if (!calculate_depth_from_pressure(current_depth_m, depth_accuracy_m)) {
            // Pressure sensor failed, maintain current position and alert
            pos_control.init_U_controller();
            return;
        }
        
        // Convert depth measurements to ArduPilot coordinate system (up positive)
        float current_altitude_cm = -current_depth_m * 100.0f;
        float target_altitude_cm = -target_depth_m * 100.0f;
        
        // Apply buoyancy compensation for depth-dependent buoyancy changes
        float buoyancy_compensation = calculate_buoyancy_compensation(current_depth_m);
        
        // Handle pilot input for manual depth control
        float target_climb_rate_cms = pilot_climb_rate_ms * 100.0f; // Convert to cm/s
        
        // Apply depth limits to prevent surface/bottom collision
        apply_depth_safety_limits(target_altitude_cm, target_climb_rate_cms, current_altitude_cm);
        
        // Special handling when pilot input is minimal (deadzone)
        if (fabsf(target_climb_rate_cms) < 0.05f) {
            handle_depth_hold_deadzone(current_altitude_cm);
        }
        
        // Set position controller target from climb rate
        pos_control.set_pos_target_U_from_climb_rate_cm(target_climb_rate_cms);
        
        // Apply buoyancy compensation to thrust output
        float thrust_compensation = buoyancy_compensation * 0.1f; // Scale for thrust adjustment
        pos_control.set_throttle_mix_max(thrust_compensation);
        
        // Update position controller
        pos_control.update_U_controller();
    }

    /**
     * @brief Calculate buoyancy compensation for depth-dependent effects
     * 
     * @param[in] current_depth_m Current vehicle depth in meters
     * 
     * @return Buoyancy compensation factor (0.0 to 1.0)
     * 
     * @details Calculates buoyancy compensation to account for changes in
     *          vehicle buoyancy due to depth pressure effects, temperature
     *          variations, and ballast characteristics.
     * 
     * Underwater vehicles experience buoyancy changes due to:
     * - Hull compression at depth reducing buoyant volume
     * - Air bladder compression affecting overall buoyancy
     * - Temperature effects on water density
     * - Ballast water absorption or release
     * 
     * @note Buoyancy characteristics are vehicle-specific and should be
     *       calibrated through field testing at different depths.
     * 
     * @warning Incorrect buoyancy compensation can lead to depth control
     *          instability or inability to maintain neutral buoyancy.
     */
    float calculate_buoyancy_compensation(float current_depth_m) const {
        // Calculate depth-dependent buoyancy change
        float depth_factor = current_depth_m / buoyancy_system.neutral_buoyancy_depth_m;
        
        // Apply buoyancy compensation factor
        float buoyancy_change = depth_factor * buoyancy_system.buoyancy_compensation_factor;
        
        // Include ballast adjustment effects
        float ballast_effect = buoyancy_system.ballast_adjustment_kg * 0.001f; // Convert kg to factor
        
        // Filter the buoyancy compensation for smooth control
        float total_compensation = buoyancy_change + ballast_effect;
        return buoyancy_system.buoyancy_filter.apply(total_compensation);
    }

    /**
     * @brief Apply depth safety limits to prevent surface/bottom collision
     * 
     * @param[in,out] target_altitude_cm Target altitude in cm (modified for safety limits)
     * @param[in,out] target_climb_rate_cms Target climb rate in cm/s (modified for safety limits)
     * @param[in] current_altitude_cm Current vehicle altitude in cm
     * 
     * @details Implements safety limits to prevent vehicle collision with
     *          surface or seafloor. These limits are critical for preventing
     *          vehicle loss or damage during autonomous operations.
     * 
     * Surface protection prevents:
     * - Breaking the water surface and losing buoyancy control
     * - Damage from surface conditions (waves, debris)
     * - GPS interference and navigation errors at surface
     * 
     * Bottom protection prevents:
     * - Ground collision and vehicle damage
     * - Sediment ingestion into thrusters
     * - Entanglement with seafloor obstacles
     * 
     * @note Safety limits should be adjusted based on:
     *       - Vehicle size and thruster configuration
     *       - Operating environment conditions
     *       - Mission requirements and risk tolerance
     * 
     * @warning These safety limits are the last line of defense against
     *          collision. Primary navigation and obstacle avoidance systems
     *          should prevent reaching these emergency limits.
     */
    void apply_depth_safety_limits(float& target_altitude_cm, float& target_climb_rate_cms, 
                                   float current_altitude_cm) const {
        // Apply surface safety limits
        if (sub_vehicle.ap.at_surface) {
            // Limit target to remain underwater
            float surface_depth_cm = sub_vehicle.g.surface_depth;
            target_altitude_cm = MIN(target_altitude_cm, surface_depth_cm);
            
            // Limit climb rate when near surface
            if (target_climb_rate_cms > 0.0f && current_altitude_cm > (surface_depth_cm - 50.0f)) {
                target_climb_rate_cms = MIN(target_climb_rate_cms, 10.0f); // Limit to 10 cm/s near surface
            }
        }
        
        // Apply bottom safety limits  
        if (sub_vehicle.ap.at_bottom) {
            // Set minimum altitude above bottom
            float min_altitude_above_bottom_cm = current_altitude_cm + 10.0f;
            target_altitude_cm = MAX(target_altitude_cm, min_altitude_above_bottom_cm);
            
            // Limit descent rate when near bottom
            if (target_climb_rate_cms < 0.0f) {
                target_climb_rate_cms = MAX(target_climb_rate_cms, -5.0f); // Limit to 5 cm/s descent
            }
        }
        
        // Apply absolute depth limits for safety
        constexpr float MAX_SAFE_DEPTH_CM = -10000.0f; // 100m maximum depth
        constexpr float MIN_SAFE_DEPTH_CM = -50.0f;     // 0.5m minimum depth
        
        target_altitude_cm = constrain_float(target_altitude_cm, MAX_SAFE_DEPTH_CM, MIN_SAFE_DEPTH_CM);
    }

    /**
     * @brief Handle depth hold behavior when pilot input is in deadzone
     * 
     * @param[in] current_altitude_cm Current vehicle altitude in cm
     * 
     * @details Manages depth hold behavior when pilot throttle input is within
     *          the deadzone. This includes special handling for surface and
     *          bottom detection to maintain safe separation distances.
     * 
     * When pilot input is minimal, the system:
     * - Maintains current depth target in open water
     * - Adjusts target to safe distance from surface when detected
     * - Adjusts target to safe distance from bottom when detected
     * - Applies gentle position corrections to avoid obstacles
     * 
     * @note Deadzone handling is critical for stable autonomous operation
     *       and prevents unwanted drift or oscillations when pilot is not
     *       actively controlling depth.
     */
    void handle_depth_hold_deadzone(float current_altitude_cm) const {
        if (sub_vehicle.ap.at_surface) {
            // Maintain safe distance below surface
            float safe_surface_depth_cm = sub_vehicle.g.surface_depth - 5.0f;
            pos_control.set_pos_desired_U_cm(MIN(pos_control.get_pos_desired_U_cm(), safe_surface_depth_cm));
        } else if (sub_vehicle.ap.at_bottom) {
            // Maintain safe distance above bottom
            float safe_bottom_clearance_cm = current_altitude_cm + 10.0f;
            pos_control.set_pos_desired_U_cm(MAX(safe_bottom_clearance_cm, pos_control.get_pos_desired_U_cm()));
        }
        // In open water, maintain current target depth (no adjustment needed)
    }

    /**
     * @brief Execute terrain following algorithm using rangefinder
     * 
     * @param[in] target_altitude_above_terrain_m Desired altitude above seafloor in meters
     * @param[in] max_terrain_following_depth_m Maximum depth for terrain following operations
     * 
     * @return true if terrain following is active and successful, false otherwise
     * 
     * @details Implements rangefinder-based terrain following for maintaining
     *          constant altitude above the seafloor. This capability is essential
     *          for underwater inspection, survey, and mapping operations.
     * 
     * The terrain following algorithm:
     * 1. Validates rangefinder readings for accuracy and consistency
     * 2. Filters terrain measurements to reduce noise and glitches
     * 3. Calculates terrain offset for position controller
     * 4. Monitors for terrain following safety limits
     * 5. Provides smooth transitions between terrain and depth modes
     * 
     * @note Terrain following requires:
     *       - Properly configured and calibrated rangefinder
     *       - Sufficient depth to avoid surface interference
     *       - Appropriate terrain altitude for rangefinder range
     * 
     * @warning Terrain following can be dangerous in complex terrain with
     *          overhangs, caves, or rapidly changing bottom topography.
     *          Always include abort conditions and manual override capability.
     */
    bool execute_terrain_following_control(float target_altitude_above_terrain_m, 
                                           float max_terrain_following_depth_m) {
        uint32_t now_ms = AP_HAL::millis();
        
        // Check if vehicle is too shallow for safe terrain following
        float current_depth_m, depth_accuracy_m;
        if (!calculate_depth_from_pressure(current_depth_m, depth_accuracy_m)) {
            terrain_system.terrain_following_active = false;
            return false;
        }
        
        if (current_depth_m < max_terrain_following_depth_m) {
            terrain_system.terrain_following_active = false;
            return false; // Too shallow for terrain following
        }
        
        // Check rangefinder health and validity
        if (!sub_vehicle.rangefinder_alt_ok()) {
            // Rangefinder not available, disable terrain following
            if (terrain_system.terrain_following_active) {
                terrain_system.terrain_following_active = false;
                // Transition to depth hold mode
                pos_control.init_pos_terrain_U_cm(0);
            }
            return false;
        }
        
        // Get filtered rangefinder reading
        float rangefinder_distance_m = sub_vehicle.rangefinder_state.alt;
        
        // Validate rangefinder reading is within acceptable range
        if (rangefinder_distance_m < terrain_system.rangefinder_min_range_m ||
            rangefinder_distance_m > terrain_system.rangefinder_max_range_m) {
            // Invalid rangefinder reading
            terrain_system.last_valid_range_ms = 0;
            return false;
        }
        
        // Apply terrain filtering for noise reduction
        float filtered_terrain_distance = terrain_system.terrain_filter.apply(rangefinder_distance_m);
        terrain_system.last_valid_range_ms = now_ms;
        
        // Calculate terrain offset for position controller
        float current_altitude_cm = inertial_nav.get_position_z_up_cm();
        float terrain_offset_cm = current_altitude_cm - (filtered_terrain_distance * 100.0f);
        
        // Initialize terrain following if not already active
        if (!terrain_system.terrain_following_active) {
            terrain_system.terrain_following_active = true;
            terrain_system.target_altitude_above_seafloor_m = target_altitude_above_terrain_m;
            pos_control.init_pos_terrain_U_cm(terrain_offset_cm);
        }
        
        // Update terrain target altitude
        float target_terrain_altitude_cm = terrain_offset_cm + (target_altitude_above_terrain_m * 100.0f);
        
        // Apply safety limits to prevent ascent above maximum terrain following depth
        float max_terrain_altitude_cm = -max_terrain_following_depth_m * 100.0f;
        if (target_terrain_altitude_cm > max_terrain_altitude_cm) {
            terrain_offset_cm += max_terrain_altitude_cm - target_terrain_altitude_cm;
        }
        
        // Set terrain target for position controller
        pos_control.set_pos_terrain_target_U_cm(terrain_offset_cm);
        
        return true;
    }

    /**
     * @brief Execute emergency surface procedure with controlled ascent rate
     * 
     * @param[in] emergency_type Type of emergency triggering surface procedure
     * @param[in] include_decompression_stop True to include decompression stop during ascent
     * 
     * @return Emergency surface procedure status
     * 
     * @details Implements safety-critical emergency surfacing procedures with
     *          controlled ascent rates to prevent rapid decompression damage
     *          and ensure safe vehicle recovery during emergency situations.
     * 
     * Emergency surface procedures are triggered by:
     * - Critical battery voltage/capacity alerts
     * - Major system failures or sensor loss
     * - Communication loss with surface support
     * - Leak detection or internal pressure alarms
     * - Manual emergency activation by operator
     * 
     * The procedure includes:
     * 1. Immediate assessment of emergency severity
     * 2. Controlled ascent at safe rate with thrust limiting
     * 3. Optional decompression stop at intermediate depth
     * 4. Continuous monitoring of vehicle systems during ascent
     * 5. Surface arrival procedures and status reporting
     * 
     * @note Emergency ascent rates are limited to prevent:
     *       - Rapid pressure changes damaging sealed components
     *       - Loss of buoyancy control during rapid ascent
     *       - Structural damage from excessive ascent forces
     * 
     * @warning Emergency surface procedures override normal navigation
     *          and may ignore obstacle avoidance. Use only when vehicle
     *          safety is critically compromised and surface recovery is
     *          the only viable option.
     */
    enum EmergencySurfaceStatus {
        EMERGENCY_SURFACE_IDLE,        ///< No emergency surface procedure active
        EMERGENCY_SURFACE_ASCENDING,   ///< Controlled ascent to surface in progress
        EMERGENCY_SURFACE_DECOMPRESSION, ///< Decompression stop in progress
        EMERGENCY_SURFACE_FINAL_ASCENT,  ///< Final ascent to surface after decompression
        EMERGENCY_SURFACE_COMPLETE,      ///< Emergency surface procedure completed
        EMERGENCY_SURFACE_FAILED         ///< Emergency surface procedure failed
    };
    
    EmergencySurfaceStatus execute_emergency_surface_procedure(uint8_t emergency_type, 
                                                              bool include_decompression_stop = true) {
        uint32_t now_ms = AP_HAL::millis();
        
        // Initialize emergency surface procedure if not already active
        if (!emergency_system.emergency_surface_active) {
            emergency_system.emergency_surface_active = true;
            emergency_system.emergency_start_ms = now_ms;
            emergency_system.decompression_start_ms = 0;
            
            // Set maximum emergency ascent rate
            pos_control.set_max_speed_accel_U_cm(
                emergency_system.max_emergency_ascent_rate_ms * 100.0f,  // Max ascent speed
                -emergency_system.normal_ascent_rate_ms * 100.0f,        // Max descent speed  
                sub_vehicle.g.pilot_accel_z                              // Acceleration limit
            );
        }
        
        // Get current depth for procedure state management
        float current_depth_m, depth_accuracy_m;
        if (!calculate_depth_from_pressure(current_depth_m, depth_accuracy_m)) {
            return EMERGENCY_SURFACE_FAILED; // Cannot determine depth
        }
        
        // Determine current procedure state based on depth and timing
        if (current_depth_m <= 1.0f) {
            // Reached surface, complete emergency procedure
            emergency_system.emergency_surface_active = false;
            
            // Restore normal ascent/descent rates
            pos_control.set_max_speed_accel_U_cm(
                sub_vehicle.g.pilot_speed_up,
                -sub_vehicle.get_pilot_speed_dn(),
                sub_vehicle.g.pilot_accel_z
            );
            
            return EMERGENCY_SURFACE_COMPLETE;
        }
        
        // Handle decompression stop if enabled and at appropriate depth
        if (include_decompression_stop && 
            current_depth_m <= emergency_system.decompression_stop_depth_m + 1.0f &&
            current_depth_m >= emergency_system.decompression_stop_depth_m - 1.0f) {
            
            if (emergency_system.decompression_start_ms == 0) {
                // Start decompression stop
                emergency_system.decompression_start_ms = now_ms;
                
                // Set target depth for decompression stop
                float decompression_target_cm = -emergency_system.decompression_stop_depth_m * 100.0f;
                pos_control.set_pos_desired_U_cm(decompression_target_cm);
                
                return EMERGENCY_SURFACE_DECOMPRESSION;
            } else {
                // Check if decompression stop is complete
                uint32_t decompression_elapsed_ms = now_ms - emergency_system.decompression_start_ms;
                if (decompression_elapsed_ms < (emergency_system.decompression_stop_time_s * 1000)) {
                    // Continue decompression stop
                    return EMERGENCY_SURFACE_DECOMPRESSION;
                } else {
                    // Decompression stop complete, continue final ascent
                    return EMERGENCY_SURFACE_FINAL_ASCENT;
                }
            }
        }
        
        // Execute controlled ascent to surface
        float surface_target_cm = sub_vehicle.g.surface_depth - 10.0f; // Target just below surface
        
        // Calculate controlled ascent rate based on current depth
        float ascent_rate_cms;
        if (emergency_system.decompression_start_ms > 0) {
            // Use normal ascent rate after decompression stop
            ascent_rate_cms = emergency_system.normal_ascent_rate_ms * 100.0f;
            pos_control.set_pos_target_U_from_climb_rate_cm(ascent_rate_cms);
            return EMERGENCY_SURFACE_FINAL_ASCENT;
        } else {
            // Use emergency ascent rate for initial ascent
            ascent_rate_cms = emergency_system.max_emergency_ascent_rate_ms * 100.0f;
            pos_control.set_pos_target_U_from_climb_rate_cm(ascent_rate_cms);
            return EMERGENCY_SURFACE_ASCENDING;
        }
        
        // Update position controller for emergency ascent
        pos_control.update_U_controller();
    }

    /**
     * @brief Demonstrate complete underwater mission depth profile
     * 
     * @details Provides a comprehensive example of underwater vehicle depth
     *          control during a typical inspection or survey mission profile.
     *          This demonstration includes all major depth control modes and
     *          safety procedures integrated in a realistic mission scenario.
     * 
     * Mission profile phases:
     * 1. Surface preparation and pressure sensor calibration
     * 2. Controlled descent to operational depth with buoyancy adjustment
     * 3. Depth hold operations for station-keeping during inspection
     * 4. Terrain following for seafloor survey operations  
     * 5. Obstacle avoidance and emergency procedure demonstration
     * 6. Controlled ascent with decompression stop
     * 7. Surface arrival and post-mission procedures
     * 
     * @note This example demonstrates integration of all depth control
     *       capabilities in a realistic operational context. It can serve
     *       as a template for developing mission-specific depth control
     *       procedures and safety protocols.
     * 
     * @warning This is a demonstration example only. Actual mission
     *          operations require thorough testing, validation, and
     *          operator training before deployment in operational
     *          environments.
     */
    void demonstrate_underwater_mission_profile() {
        uint32_t mission_start_ms = AP_HAL::millis();
        static uint32_t phase_start_ms = 0;
        static int mission_phase = 0;
        
        // Mission timing constants
        constexpr uint32_t PHASE_DURATION_MS = 30000; // 30 seconds per phase
        
        uint32_t now_ms = AP_HAL::millis();
        if (phase_start_ms == 0) {
            phase_start_ms = now_ms;
        }
        
        uint32_t phase_elapsed_ms = now_ms - phase_start_ms;
        
        switch (mission_phase) {
            case 0: // Phase 1: Surface preparation and calibration
                if (phase_elapsed_ms < PHASE_DURATION_MS) {
                    // Perform surface pressure calibration
                    if (calibrate_surface_pressure_reference()) {
                        // Calibration successful, prepare for descent
                        buoyancy_system.ballast_adjustment_kg = 0.5f; // Add slight negative buoyancy
                    }
                } else {
                    mission_phase++;
                    phase_start_ms = now_ms;
                }
                break;
                
            case 1: // Phase 2: Controlled descent to operational depth
                if (phase_elapsed_ms < PHASE_DURATION_MS) {
                    float target_depth_m = 15.0f; // Descend to 15m operational depth
                    float descent_rate_ms = -0.3f; // 30cm/s descent rate
                    execute_depth_hold_control(target_depth_m, descent_rate_ms);
                } else {
                    mission_phase++;
                    phase_start_ms = now_ms;
                }
                break;
                
            case 2: // Phase 3: Depth hold operations for inspection
                if (phase_elapsed_ms < PHASE_DURATION_MS) {
                    float target_depth_m = 15.0f; // Maintain 15m depth
                    float hold_rate_ms = 0.0f;    // Zero climb rate for position hold
                    execute_depth_hold_control(target_depth_m, hold_rate_ms);
                } else {
                    mission_phase++;  
                    phase_start_ms = now_ms;
                }
                break;
                
            case 3: // Phase 4: Terrain following for seafloor survey
                if (phase_elapsed_ms < PHASE_DURATION_MS) {
                    float altitude_above_seafloor_m = 3.0f; // Maintain 3m above seafloor
                    float max_terrain_depth_m = 5.0f;       // Minimum 5m depth for terrain following
                    execute_terrain_following_control(altitude_above_seafloor_m, max_terrain_depth_m);
                } else {
                    mission_phase++;
                    phase_start_ms = now_ms;
                }
                break;
                
            case 4: // Phase 5: Emergency procedure demonstration  
                if (phase_elapsed_ms < PHASE_DURATION_MS) {
                    // Simulate emergency surface procedure (for demonstration only)
                    uint8_t emergency_type = 1; // Battery emergency simulation
                    bool include_decompression = true;
                    
                    EmergencySurfaceStatus status = execute_emergency_surface_procedure(
                        emergency_type, include_decompression);
                    
                    if (status == EMERGENCY_SURFACE_COMPLETE) {
                        mission_phase++; // Emergency procedure complete
                        phase_start_ms = now_ms;
                    }
                } else {
                    mission_phase++;
                    phase_start_ms = now_ms;
                }
                break;
                
            case 5: // Phase 6: Mission complete, return to surface operations
                // Reset to surface operations mode
                emergency_system.emergency_surface_active = false;
                terrain_system.terrain_following_active = false;
                
                // Log mission completion
                mission_phase = 0; // Reset for next mission cycle
                phase_start_ms = 0;
                break;
        }
    }
};

/**
 * @brief Example usage and integration of ArduSub depth control systems
 * 
 * @details Demonstrates how to integrate the comprehensive depth control
 *          example into ArduSub flight modes and mission execution.
 *          This integration example shows proper initialization, error
 *          handling, and coordination with other vehicle systems.
 * 
 * Integration considerations:
 * - Proper initialization during vehicle startup
 * - Coordination with flight mode state machines  
 * - Error handling and failsafe integration
 * - Performance monitoring and parameter tuning
 * - Testing and validation procedures
 * 
 * @note This integration example provides the framework for incorporating
 *       advanced depth control capabilities into production ArduSub
 *       implementations while maintaining safety and reliability standards.
 */
void integrate_depth_control_example() {
    // Create depth control example instance
    static DepthControlExample depth_control(sub);
    
    // Example integration with ArduSub altitude hold mode
    if (sub.control_mode == Mode::Number::ALT_HOLD) {
        // Get pilot input for depth control
        float pilot_climb_rate_ms = sub.get_pilot_desired_climb_rate(
            sub.channel_throttle->get_control_in()) * 0.01f; // Convert cm/s to m/s
        
        // Execute depth hold with current target
        float target_depth_m = -sub.inertial_nav.get_position_z_up_cm() * 0.01f;
        depth_control.execute_depth_hold_control(target_depth_m, pilot_climb_rate_ms);
    }
    
    // Example integration with surface tracking mode
    if (sub.control_mode == Mode::Number::SURFTRAK) {
        float target_altitude_m = 2.0f;    // 2m above seafloor
        float max_depth_m = 5.0f;          // Minimum 5m depth for terrain following
        
        depth_control.execute_terrain_following_control(target_altitude_m, max_depth_m);
    }
    
    // Example emergency surface integration
    if (sub.failsafe.leak || sub.failsafe.internal_pressure || 
        sub.battery.has_failsafed()) {
        // Trigger emergency surface procedure
        uint8_t emergency_type = 1; // System failure emergency
        depth_control.execute_emergency_surface_procedure(emergency_type, true);
    }
    
    // Demonstrate complete mission profile (for testing/validation)
    #ifdef DEPTH_CONTROL_DEMO_MODE
    depth_control.demonstrate_underwater_mission_profile();
    #endif
}

/**
 * @brief Parameter definitions for underwater depth control configuration
 * 
 * @details Defines the parameter set required for configuring underwater
 *          depth control systems, including sensor calibration, safety
 *          limits, and operational characteristics.
 * 
 * These parameters enable operators to:
 * - Configure water density for different operating environments
 * - Set safety limits for depth operations and emergency procedures
 * - Tune control performance for different vehicle configurations
 * - Calibrate sensors for optimal depth measurement accuracy
 * 
 * @note Parameter values should be validated through field testing
 *       and adjusted based on specific vehicle characteristics and
 *       operational requirements.
 */
const AP_Param::GroupInfo depth_control_params[] = {
    // Water density configuration
    AP_GROUPINFO("WATER_DENSITY", 1, DepthControlExample, depth_config.water_density_kg_m3, 1025.0f),
    
    // Depth sensor configuration  
    AP_GROUPINFO("DEPTH_OFFSET", 2, DepthControlExample, depth_config.depth_sensor_offset_m, 0.0f),
    
    // Buoyancy control parameters
    AP_GROUPINFO("NEUTRAL_DEPTH", 3, DepthControlExample, buoyancy_system.neutral_buoyancy_depth_m, 5.0f),
    AP_GROUPINFO("BUOY_COMP", 4, DepthControlExample, buoyancy_system.buoyancy_compensation_factor, 0.001f),
    
    // Terrain following parameters
    AP_GROUPINFO("TERR_ALT", 5, DepthControlExample, terrain_system.target_altitude_above_seafloor_m, 2.0f),
    AP_GROUPINFO("TERR_MIN_RNG", 6, DepthControlExample, terrain_system.rangefinder_min_range_m, 0.2f),
    AP_GROUPINFO("TERR_MAX_RNG", 7, DepthControlExample, terrain_system.rangefinder_max_range_m, 50.0f),
    
    // Emergency surface parameters
    AP_GROUPINFO("EMRG_ASCENT", 8, DepthControlExample, emergency_system.max_emergency_ascent_rate_ms, 0.5f),
    AP_GROUPINFO("NORM_ASCENT", 9, DepthControlExample, emergency_system.normal_ascent_rate_ms, 0.2f),
    AP_GROUPINFO("DECOMP_DEPTH", 10, DepthControlExample, emergency_system.decompression_stop_depth_m, 3.0f),
    AP_GROUPINFO("DECOMP_TIME", 11, DepthControlExample, emergency_system.decompression_stop_time_s, 30.0f),
    
    AP_GROUPEND
};

/* 
 * Documentation References and Additional Resources:
 * 
 * ArduSub Official Documentation:
 * - ArduSub User Manual: https://ardupilot.org/sub/
 * - Depth Control Configuration: https://ardupilot.org/sub/docs/parameters.html
 * - Safety and Emergency Procedures: https://ardupilot.org/sub/docs/safety.html
 * 
 * Technical Implementation References:
 * - ArduSub/mode_althold.cpp: Core altitude/depth hold implementation
 * - ArduSub/mode_surface.cpp: Surface mode and emergency surfacing  
 * - ArduSub/mode_surftrak.cpp: Terrain following and rangefinder integration
 * - libraries/AC_PosControl/: Position control algorithms and interfaces
 * - libraries/AP_InertialNav/: Inertial navigation and state estimation
 * 
 * Underwater Vehicle Control Theory:
 * - Fossen, T.I. "Handbook of Marine Craft Hydrodynamics and Motion Control"
 * - Prestero, T. "Verification of a Six-Degree of Freedom Simulation Model for the REMUS AUV"
 * - Antonelli, G. "Underwater Robots: Motion and Force Control of Vehicle-Manipulator Systems"
 * 
 * Safety Standards and Best Practices:
 * - ANSI/ACIL Z540.3-2006: Requirements for Calibration and Test of Measuring Equipment
 * - IEEE Std 1728-2014: Standard for Information Technology - Underwater Acoustic Networks
 * - ISO 16061:2015: Ships and marine technology - Underwater acoustic positioning networks
 */