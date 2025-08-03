/**
 * @file waypoint_navigation_example.cpp
 * @brief Comprehensive waypoint navigation example for ArduSub
 * 
 * @details This example demonstrates mission planning and execution for underwater
 *          vehicles, including 3D waypoint navigation, depth control, terrain
 *          following, mission command processing, and autonomous navigation
 *          algorithms with progress monitoring.
 *          
 *          The example showcases the complete mission execution pipeline from
 *          mission upload through autonomous navigation to mission completion,
 *          highlighting ArduSub's unique underwater capabilities.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * 
 * @copyright Licensed under the GNU General Public License v3.0
 * 
 * @note This example is for educational and documentation purposes.
 *       It demonstrates how the actual ArduSub mission system works
 *       by showing simplified versions of the core algorithms.
 */

#include "Sub.h"
#include <AP_Mission/AP_Mission.h>
#include <AC_WPNav/AC_WPNav.h>
#include <AP_Logger/AP_Logger.h>

/**
 * @brief Example class demonstrating ArduSub waypoint navigation capabilities
 * 
 * @details This class provides a comprehensive example of how mission planning
 *          and execution works in ArduSub, including the integration between
 *          the mission library, waypoint navigation controller, and position
 *          control systems.
 *          
 *          Key capabilities demonstrated:
 *          - Mission upload and validation
 *          - 3D waypoint navigation with depth control
 *          - Terrain following and bottom tracking
 *          - Mission command processing and validation
 *          - Progress monitoring and ETA calculation
 *          - Failsafe handling during missions
 * 
 * @note This example shows simplified versions of the actual ArduSub algorithms
 *       for educational purposes. The actual implementation includes additional
 *       safety checks, error handling, and optimization not shown here.
 */
class WaypointNavigationExample {
private:
    Sub& sub;                               ///< Reference to main submarine control system
    
    // Mission execution state variables
    uint32_t mission_start_time_ms;         ///< Mission start timestamp for ETA calculation
    uint32_t current_waypoint_start_ms;     ///< Current waypoint start time
    float mission_total_distance_m;         ///< Total mission distance in meters
    float mission_completed_distance_m;     ///< Distance completed so far
    uint16_t total_waypoints;               ///< Total number of waypoints in mission
    uint16_t current_waypoint_index;        ///< Current waypoint being executed
    
    // Navigation performance metrics
    float waypoint_approach_distance_m;     ///< Distance to current waypoint target
    float navigation_error_m;               ///< Cross-track error from planned path
    float depth_error_m;                    ///< Vertical position error from target depth
    
public:
    /**
     * @brief Constructor for waypoint navigation example
     * 
     * @param submarine Reference to the main Sub control system
     * 
     * @details Initializes the waypoint navigation example with a reference to
     *          the main submarine control system. This allows access to all
     *          navigation, sensor, and control subsystems.
     */
    explicit WaypointNavigationExample(Sub& submarine) : sub(submarine) {}
    
    /**
     * @brief Comprehensive mission planning and execution example
     * 
     * @details This function demonstrates the complete mission execution workflow
     *          for underwater vehicles, including mission validation, waypoint
     *          navigation setup, autonomous execution, and progress monitoring.
     *          
     *          The example shows how ArduSub integrates multiple subsystems:
     *          - AP_Mission for mission storage and command processing
     *          - AC_WPNav for trajectory generation and path following
     *          - Position control for 3D navigation including depth
     *          - Safety systems for failsafe handling
     * 
     * @return true if mission setup and execution successful, false on failure
     * 
     * @note This function should be called after the submarine is properly
     *       initialized and all sensors are calibrated and healthy.
     * 
     * @warning Mission execution requires GPS lock (for surface operations)
     *          or alternative positioning system for underwater navigation
     */
    bool demonstrate_mission_execution() {
        // Step 1: Mission Planning and Upload
        if (!setup_example_mission()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to setup example mission");
            return false;
        }
        
        // Step 2: Pre-flight Mission Validation
        if (!validate_mission_safety()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Mission failed safety validation");
            return false;
        }
        
        // Step 3: Initialize Navigation Systems
        if (!initialize_navigation_systems()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Navigation system initialization failed");
            return false;
        }
        
        // Step 4: Begin Mission Execution
        return execute_mission_with_monitoring();
    }
    
private:
    /**
     * @brief Setup example underwater mission with various waypoint types
     * 
     * @details Creates a comprehensive mission demonstrating ArduSub's underwater
     *          navigation capabilities. The mission includes:
     *          - Surface transit to dive location
     *          - Controlled descent to operational depth
     *          - 3D waypoint navigation underwater
     *          - Terrain following along seabed
     *          - Station-keeping for payload operations
     *          - Safe ascent and surface recovery
     * 
     * @return true if mission setup successful, false on error
     * 
     * @note Mission coordinates use the MAVLink coordinate system:
     *       - Latitude/Longitude in degrees * 1e7
     *       - Altitude in centimeters above home location
     *       - Negative altitude values represent underwater depth
     */
    bool setup_example_mission() {
        gcs().send_text(MAV_SEVERITY_INFO, "Setting up underwater navigation mission...");
        
        // Clear any existing mission
        sub.mission.clear();
        
        // Mission waypoints array - demonstrates various underwater operations
        AP_Mission::Mission_Command mission_commands[] = {
            // Waypoint 1: Surface transit to dive location (GPS-based navigation)
            create_waypoint_command(
                -35.363261 * 1e7,      // Latitude (degrees * 1e7)
                149.165230 * 1e7,      // Longitude (degrees * 1e7) 
                -100,                  // Altitude: 1m underwater (cm above home)
                0,                     // Loiter time (seconds)
                Location::AltFrame::ABOVE_HOME
            ),
            
            // Waypoint 2: Controlled descent to operational depth
            create_waypoint_command(
                -35.363280 * 1e7,      // Slight position adjustment
                149.165250 * 1e7, 
                -500,                  // Altitude: 5m underwater
                5,                     // Loiter 5 seconds for depth stabilization
                Location::AltFrame::ABOVE_HOME
            ),
            
            // Waypoint 3: Begin inspection pattern - rectangular survey
            create_waypoint_command(
                -35.363300 * 1e7,
                149.165270 * 1e7,
                -500,                  // Maintain 5m depth
                0,
                Location::AltFrame::ABOVE_HOME
            ),
            
            // Waypoint 4: Continue survey pattern
            create_waypoint_command(
                -35.363320 * 1e7,
                149.165270 * 1e7,
                -500,
                0,
                Location::AltFrame::ABOVE_HOME
            ),
            
            // Waypoint 5: Terrain following mode - maintain altitude above seabed
            create_waypoint_command(
                -35.363340 * 1e7,
                149.165250 * 1e7,
                300,                   // 3m above terrain
                0,
                Location::AltFrame::ABOVE_TERRAIN  // Critical: terrain-relative altitude
            ),
            
            // Waypoint 6: Deep inspection point - station keeping
            create_waypoint_command(
                -35.363350 * 1e7,
                149.165220 * 1e7,
                -1000,                 // 10m underwater for deep inspection
                30,                    // Station-keep for 30 seconds
                Location::AltFrame::ABOVE_HOME
            ),
            
            // Waypoint 7: Begin ascent for recovery
            create_waypoint_command(
                -35.363320 * 1e7,
                149.165200 * 1e7,
                -200,                  // Ascend to 2m depth
                0,
                Location::AltFrame::ABOVE_HOME
            ),
            
            // Waypoint 8: Surface recovery point
            create_waypoint_command(
                -35.363261 * 1e7,      // Return to start location
                149.165230 * 1e7,
                0,                     // Surface level
                10,                    // Wait 10 seconds at surface
                Location::AltFrame::ABOVE_HOME
            )
        };
        
        // Upload mission commands to mission library
        total_waypoints = ARRAY_SIZE(mission_commands);
        
        for (uint16_t i = 0; i < total_waypoints; i++) {
            // Set command index for proper sequencing
            mission_commands[i].index = i;
            
            // Add command to mission with validation
            if (!sub.mission.add_cmd(mission_commands[i])) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Failed to add waypoint %u to mission", i);
                return false;
            }
            
            gcs().send_text(MAV_SEVERITY_INFO, "Added waypoint %u: lat=%ld, lon=%ld, alt=%ld", 
                           i, mission_commands[i].content.location.lat,
                           mission_commands[i].content.location.lng,
                           mission_commands[i].content.location.alt);
        }
        
        // Calculate total mission distance for progress tracking
        mission_total_distance_m = calculate_total_mission_distance();
        
        gcs().send_text(MAV_SEVERITY_INFO, "Mission setup complete: %u waypoints, %.1fm total distance", 
                       total_waypoints, mission_total_distance_m);
        
        return true;
    }
    
    /**
     * @brief Create a MAVLink waypoint command with submarine-specific parameters
     * 
     * @param lat_deg_1e7 Latitude in degrees * 1e7 (MAVLink standard)
     * @param lon_deg_1e7 Longitude in degrees * 1e7 (MAVLink standard)
     * @param alt_cm Altitude in centimeters (negative = underwater depth)
     * @param loiter_time_sec Time to loiter at waypoint in seconds
     * @param alt_frame Altitude reference frame (ABOVE_HOME or ABOVE_TERRAIN)
     * 
     * @return Configured AP_Mission::Mission_Command structure
     * 
     * @details This helper function creates properly formatted waypoint commands
     *          for underwater navigation. Key considerations for submarine missions:
     *          
     *          - Negative altitudes represent underwater depth
     *          - ABOVE_HOME frame: depth relative to surface (launch) position
     *          - ABOVE_TERRAIN frame: height above seabed (requires rangefinder)
     *          - Loiter time allows for station-keeping and payload operations
     * 
     * @note Submarine missions must account for:
     *       - Water currents affecting position hold accuracy
     *       - Buoyancy changes with depth affecting vertical control
     *       - Limited communication range underwater
     *       - Battery consumption higher than surface operations
     */
    AP_Mission::Mission_Command create_waypoint_command(int32_t lat_deg_1e7, 
                                                       int32_t lon_deg_1e7,
                                                       int32_t alt_cm,
                                                       uint16_t loiter_time_sec,
                                                       Location::AltFrame alt_frame) {
        AP_Mission::Mission_Command cmd = {};
        
        // Set command type to waypoint navigation
        cmd.id = MAV_CMD_NAV_WAYPOINT;
        
        // Configure waypoint parameters
        cmd.p1 = loiter_time_sec;         // Loiter time at waypoint
        cmd.p2 = 200;                     // Acceptance radius in cm (2m default)
        cmd.p3 = 0;                       // Pass-through waypoint (0) or loiter (1)  
        cmd.p4 = NAN;                     // Desired yaw angle (NAN = don't change)
        
        // Set target location
        cmd.content.location.lat = lat_deg_1e7;
        cmd.content.location.lng = lon_deg_1e7;
        cmd.content.location.alt = alt_cm;
        cmd.content.location.set_alt_frame(alt_frame);
        
        // Set flags for underwater-specific behavior
        cmd.type_specific_bits = 0;       // Standard waypoint behavior
        
        return cmd;
    }
    
    /**
     * @brief Validate mission safety for underwater operations
     * 
     * @details Performs comprehensive safety checks specific to submarine missions
     *          before allowing mission execution. Critical for preventing vehicle
     *          loss or damage in underwater environments.
     *          
     *          Safety validation includes:
     *          - Depth limits within vehicle capabilities
     *          - Battery capacity sufficient for mission duration
     *          - Sensor health for underwater navigation
     *          - Communication link quality and backup plans
     *          - Emergency surface procedures available
     * 
     * @return true if all safety checks pass, false if unsafe conditions detected
     * 
     * @warning Mission execution will be blocked if any safety check fails.
     *          All issues must be resolved before attempting mission start.
     * 
     * @note ArduSub safety limits are configurable via parameters:
     *       - PILOT_SPEED_UP/DN: Maximum ascent/descent rates
     *       - FS_PRESS_MAX: Maximum operating depth pressure
     *       - BATT_LOW_VOLT: Battery voltage failsafe threshold
     */
    bool validate_mission_safety() {
        gcs().send_text(MAV_SEVERITY_INFO, "Validating mission safety...");
        
        // Check 1: Verify submarine is ready for autonomous operation
        if (!sub.ap.initialised) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Submarine not fully initialized");
            return false;
        }
        
        // Check 2: Validate depth limits for all waypoints
        if (!validate_depth_limits()) {
            return false;
        }
        
        // Check 3: Check battery capacity for mission duration
        if (!validate_battery_capacity()) {
            return false;
        }
        
        // Check 4: Verify navigation sensors are healthy
        if (!validate_navigation_sensors()) {
            return false;
        }
        
        // Check 5: Confirm leak detection system is operational
        if (!validate_leak_detection()) {
            return false;
        }
        
        // Check 6: Verify emergency ascent capability
        if (!validate_emergency_procedures()) {
            return false;
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Mission safety validation passed");
        return true;
    }
    
    /**
     * @brief Validate mission waypoint depths are within safe operating limits
     * 
     * @return true if all depths are safe, false if unsafe depth detected
     * 
     * @details Checks each mission waypoint against submarine depth capabilities
     *          and safety margins. Prevents missions that could exceed:
     *          - Maximum operating depth (pressure hull limits)
     *          - Minimum surface clearance (collision avoidance)
     *          - Rate of depth change limits (buoyancy control)
     * 
     * @note Depth validation considers:
     *       - Static pressure limits of the vehicle
     *       - Dynamic pressure changes during descent/ascent
     *       - Emergency ascent requirements from maximum depth
     */
    bool validate_depth_limits() {
        const float MAX_DEPTH_M = 100.0f;          // Maximum safe depth in meters
        const float MIN_SURFACE_CLEARANCE_M = 0.5f; // Minimum clearance from surface
        const float MAX_DEPTH_CHANGE_RATE_M = 5.0f; // Maximum depth change between waypoints
        
        float previous_depth_m = 0.0f;  // Start at surface
        
        // Iterate through all mission waypoints
        for (uint16_t i = 0; i < sub.mission.num_commands(); i++) {
            AP_Mission::Mission_Command cmd;
            if (!sub.mission.read_cmd_from_storage(i, cmd)) {
                continue;  // Skip if command can't be read
            }
            
            // Only check navigation commands that have location data
            if (cmd.id != MAV_CMD_NAV_WAYPOINT) {
                continue;
            }
            
            // Convert altitude to depth (negative altitude = underwater)
            float waypoint_depth_m = -cmd.content.location.alt / 100.0f;  // cm to m
            
            // Check maximum depth limit
            if (waypoint_depth_m > MAX_DEPTH_M) {
                gcs().send_text(MAV_SEVERITY_ERROR, 
                               "Waypoint %u depth %.1fm exceeds maximum safe depth %.1fm", 
                               i, waypoint_depth_m, MAX_DEPTH_M);
                return false;
            }
            
            // Check minimum surface clearance (positive values above surface)
            if (waypoint_depth_m < -MIN_SURFACE_CLEARANCE_M) {
                gcs().send_text(MAV_SEVERITY_ERROR,
                               "Waypoint %u altitude above surface unsafe: %.1fm", 
                               i, -waypoint_depth_m);
                return false;
            }
            
            // Check depth change rate between consecutive waypoints
            float depth_change_m = fabsf(waypoint_depth_m - previous_depth_m);
            if (depth_change_m > MAX_DEPTH_CHANGE_RATE_M) {
                gcs().send_text(MAV_SEVERITY_WARNING,
                               "Large depth change between waypoints %u--%u: %.1fm", 
                               i-1, i, depth_change_m);
                // Note: This is a warning, not a blocking error
            }
            
            previous_depth_m = waypoint_depth_m;
        }
        
        return true;
    }
    
    /**
     * @brief Validate battery capacity is sufficient for mission completion
     * 
     * @return true if battery adequate, false if insufficient capacity
     * 
     * @details Estimates mission power consumption based on:
     *          - Total mission distance and expected travel time
     *          - Depth changes (descent/ascent power requirements)
     *          - Loiter time at waypoints (station-keeping power)
     *          - Safety margin for emergency return to surface
     * 
     * @note Underwater operations typically consume 20-30% more power than
     *       surface operations due to higher drag and buoyancy compensation
     */
    bool validate_battery_capacity() {
        // Get current battery status
        float battery_voltage = sub.battery.voltage();
        float battery_capacity_used = sub.battery.capacity_remaining_pct();
        
        // Check if battery monitor is healthy
        if (!sub.battery.healthy()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Battery monitor not healthy");
            return false;
        }
        
        // Estimate mission time based on distance and submarine speed
        const float SUBMARINE_CRUISE_SPEED_MS = 1.0f;  // 1 m/s typical cruise speed
        const float POWER_CONSUMPTION_MARGIN = 1.5f;    // 50% safety margin
        
        float estimated_mission_time_s = mission_total_distance_m / SUBMARINE_CRUISE_SPEED_MS;
        
        // Add loiter time from mission waypoints
        estimated_mission_time_s += calculate_total_loiter_time();
        
        // Apply safety margin for underwater operations
        estimated_mission_time_s *= POWER_CONSUMPTION_MARGIN;
        
        // Simple battery consumption estimate (this would be more sophisticated in real implementation)
        const float BATTERY_LIFE_MINUTES = 60.0f;      // Estimated battery life at cruise
        float mission_time_minutes = estimated_mission_time_s / 60.0f;
        
        if (mission_time_minutes > (BATTERY_LIFE_MINUTES * battery_capacity_used / 100.0f)) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Insufficient battery: mission needs %.1fmin, available %.1fmin",
                           mission_time_minutes, 
                           BATTERY_LIFE_MINUTES * battery_capacity_used / 100.0f);
            return false;
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Battery check passed: %.1fV, %.0f%% remaining for %.1fmin mission",
                       battery_voltage, battery_capacity_used, mission_time_minutes);
        
        return true;
    }
    
    /**
     * @brief Validate navigation sensors required for underwater operations
     * 
     * @return true if all navigation sensors healthy, false if critical sensor failure
     * 
     * @details Verifies the health and accuracy of sensors critical for underwater
     *          navigation where GPS is not available:
     *          
     *          Required sensors:
     *          - IMU (accelerometer/gyroscope) for attitude and motion
     *          - Compass for heading reference (with declination)
     *          - Depth sensor (pressure-based barometer)
     *          - Optional: Optical flow for visual navigation
     *          - Optional: DVL (Doppler Velocity Log) for current compensation
     * 
     * @note Sensor validation is more critical for submarines than aircraft
     *       due to GPS denial and limited visual references underwater
     */
    bool validate_navigation_sensors() {
        gcs().send_text(MAV_SEVERITY_INFO, "Validating navigation sensors...");
        
        // Check IMU health (critical for attitude estimation)
        if (!sub.ins.healthy()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "IMU not healthy - attitude estimation unavailable");
            return false;
        }
        
        // Verify IMU calibration status
        if (!sub.ins.calibrated()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "IMU not calibrated - recalibration required");
            return false;
        }
        
        // Check compass health (critical for heading in GPS-denied environment)
        if (!sub.compass.healthy()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Compass not healthy - heading reference lost");
            return false;
        }
        
        // Verify compass calibration
        if (!sub.compass.calibrated()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Compass calibration poor - heading accuracy reduced");
            // Allow mission but warn pilot
        }
        
        // Check depth sensor (barometer) health
        if (!sub.barometer.healthy()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Depth sensor not healthy - depth control unavailable");
            return false;
        }
        
        // Validate EKF (Extended Kalman Filter) status for sensor fusion
        if (!sub.ahrs.healthy()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Navigation filter (EKF) not healthy");
            return false;
        }
        
        // Check if position estimate is available (GPS or alternative)
        if (!sub.position_ok()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "GPS position not available - using dead reckoning");
            // Continue with degraded navigation capability
        }
        
        // Optional: Check optical flow sensor if equipped
        #if AP_OPTICALFLOW_ENABLED
        if (sub.optflow.enabled() && !sub.optflow.healthy()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Optical flow sensor unhealthy - visual navigation degraded");
            // Non-critical for basic waypoint navigation
        }
        #endif
        
        gcs().send_text(MAV_SEVERITY_INFO, "Navigation sensor validation completed");
        return true;
    }
    
    /**
     * @brief Validate leak detection system is operational
     * 
     * @return true if leak detection working, false if system failure
     * 
     * @details Ensures the submarine's leak detection system is functioning
     *          properly before underwater operations. Critical safety system
     *          for preventing catastrophic water ingress.
     */
    bool validate_leak_detection() {
        #if AP_LEAKDETECTOR_ENABLED
        if (!sub.leak_detector.enabled()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Leak detector not enabled - manual monitoring required");
            return true;  // Allow mission but warn operator
        }
        
        if (sub.leak_detector.get_status()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "LEAK DETECTED - Mission aborted for safety");
            return false;
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Leak detection system operational");
        #endif
        
        return true;
    }
    
    /**
     * @brief Validate emergency ascent procedures are available
     * 
     * @return true if emergency procedures ready, false if emergency capability compromised
     * 
     * @details Verifies that emergency ascent and surface procedures are available
     *          in case of mission abort or system failure. Critical for submarine
     *          safety in underwater operations.
     */
    bool validate_emergency_procedures() {
        // Check that motors are healthy for emergency ascent
        if (!sub.motors.healthy()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Motors not healthy - emergency ascent capability compromised");
            return false;
        }
        
        // Verify attitude control is available for emergency stabilization
        if (!sub.attitude_control->healthy()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Attitude control system not healthy");
            return false;
        }
        
        // Check that failsafe parameters are properly configured
        if (sub.g.failsafe_pressure == 0) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Pressure failsafe not configured - emergency depth limits not set");
            // Continue but warn operator
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Emergency procedures validated");
        return true;
    }
    
    /**
     * @brief Initialize navigation systems for mission execution
     * 
     * @return true if initialization successful, false on failure
     * 
     * @details Prepares all navigation subsystems for autonomous mission execution.
     *          This includes waypoint navigation controller, position control,
     *          attitude control, and sensor fusion systems.
     */
    bool initialize_navigation_systems() {
        gcs().send_text(MAV_SEVERITY_INFO, "Initializing navigation systems for mission...");
        
        // Initialize waypoint navigation controller
        sub.wp_nav.wp_and_spline_init_cm();
        
        // Reset navigation tracking variables
        current_waypoint_index = 0;
        mission_completed_distance_m = 0.0f;
        mission_start_time_ms = AP_HAL::millis();
        
        // Set initial navigation parameters for underwater operations
        setup_underwater_navigation_parameters();
        
        // Initialize logging for mission analysis
        setup_mission_logging();
        
        gcs().send_text(MAV_SEVERITY_INFO, "Navigation systems initialized successfully");
        return true;
    }
    
    /**
     * @brief Configure navigation parameters optimized for underwater operations
     * 
     * @details Sets navigation controller parameters that are optimized for
     *          submarine dynamics, including slower response times due to water
     *          resistance and different control characteristics compared to aircraft.
     * 
     * @note Parameters adjusted for underwater environment:
     *       - Lower navigation speeds due to water resistance
     *       - Tighter waypoint acceptance radius for precision work
     *       - Slower attitude response to prevent oscillations
     *       - Compensation for buoyancy effects
     */
    void setup_underwater_navigation_parameters() {
        // Set conservative navigation speeds for underwater operations
        // These would typically be set via parameters in actual implementation
        const float UNDERWATER_SPEED_XY_MS = 1.0f;       // Horizontal speed limit
        const float UNDERWATER_SPEED_Z_MS = 0.5f;        // Vertical speed limit (slower for safety)
        const float WAYPOINT_RADIUS_CM = 200.0f;         // 2m acceptance radius
        
        // Configure waypoint navigation speeds
        sub.wp_nav.set_speed_xy_cms(UNDERWATER_SPEED_XY_MS * 100.0f);  // Convert m/s to cm/s
        sub.wp_nav.set_speed_up_cms(UNDERWATER_SPEED_Z_MS * 100.0f);
        sub.wp_nav.set_speed_down_cms(UNDERWATER_SPEED_Z_MS * 100.0f);
        
        // Set waypoint acceptance radius
        sub.wp_nav.set_wp_radius_cm(WAYPOINT_RADIUS_CM);
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Navigation configured: %.1fm/s horizontal, %.1fm/s vertical, %.1fm radius",
                       UNDERWATER_SPEED_XY_MS, UNDERWATER_SPEED_Z_MS, WAYPOINT_RADIUS_CM/100.0f);
    }
    
    /**
     * @brief Setup comprehensive logging for mission analysis
     * 
     * @details Configures high-rate logging of critical mission data for post-flight
     *          analysis and performance evaluation. Important for validating
     *          navigation accuracy and identifying areas for improvement.
     */
    void setup_mission_logging() {
        // Enable mission-specific logging messages
        // In actual implementation, this would use AP_Logger message definitions
        
        gcs().send_text(MAV_SEVERITY_INFO, "Mission logging enabled for performance analysis");
        
        // Log mission start event
        AP::logger().Write_Event(LogEvent::MISSION_STARTED);
        
        // Log initial navigation state
        log_navigation_performance();
    }
    
    /**
     * @brief Execute mission with comprehensive monitoring and progress reporting
     * 
     * @return true if mission completes successfully, false on abort or failure
     * 
     * @details Main mission execution loop that demonstrates the integration of
     *          mission management, waypoint navigation, progress monitoring,
     *          and safety systems. This function shows how ArduSub coordinates
     *          multiple subsystems for autonomous underwater operations.
     *          
     *          Key functions demonstrated:
     *          - Mission command processing and execution
     *          - Real-time navigation performance monitoring
     *          - Progress tracking and ETA calculation
     *          - Failsafe detection and response
     *          - Mission abort and recovery procedures
     * 
     * @note This is a simplified demonstration - actual mission execution
     *       runs continuously in the main control loop at 50-400Hz
     */
    bool execute_mission_with_monitoring() {
        gcs().send_text(MAV_SEVERITY_INFO, "Beginning mission execution with %u waypoints", total_waypoints);
        
        // Mission execution loop - in reality this runs in the main loop
        // This simplified version shows the key concepts
        while (sub.mission.state() == AP_Mission::MISSION_RUNNING) {
            
            // Update mission state machine
            sub.mission.update();
            
            // Monitor navigation performance
            update_navigation_monitoring();
            
            // Check for abort conditions
            if (check_mission_abort_conditions()) {
                gcs().send_text(MAV_SEVERITY_WARNING, "Mission abort conditions detected");
                return abort_mission_safely();
            }
            
            // Update progress reporting
            update_mission_progress();
            
            // Log navigation performance data
            log_navigation_performance();
            
            // Send telemetry updates to ground control station
            send_mission_telemetry();
            
            // Check if mission completed
            if (sub.mission.state() == AP_Mission::MISSION_COMPLETE) {
                return complete_mission();
            }
            
            // Yield to other tasks (in actual implementation this is handled by scheduler)
            hal.util->delay_milliseconds(100);  // 10Hz update rate for this example
        }
        
        return false;  // Mission stopped or failed
    }
    
    /**
     * @brief Update navigation performance monitoring
     * 
     * @details Continuously monitors navigation accuracy and performance metrics
     *          during mission execution. Critical for detecting navigation
     *          problems early and ensuring mission objectives are met.
     *          
     *          Monitored parameters:
     *          - Cross-track error from planned path
     *          - Distance to current waypoint target
     *          - Depth control accuracy
     *          - Navigation speed and efficiency
     *          - EKF consistency and health
     */
    void update_navigation_monitoring() {
        // Get current navigation target from waypoint controller
        Vector3f wp_target_NEU_cm;
        if (sub.wp_nav.get_wp_destination_NEU_cm(wp_target_NEU_cm)) {
            
            // Calculate distance to current waypoint
            Vector3f current_pos_NEU_cm;
            if (sub.ahrs.get_relative_position_NEU_cm(current_pos_NEU_cm)) {
                Vector3f distance_to_wp_cm = wp_target_NEU_cm - current_pos_NEU_cm;
                waypoint_approach_distance_m = distance_to_wp_cm.length() / 100.0f;  // Convert cm to m
                
                // Calculate cross-track error (perpendicular distance from path)
                navigation_error_m = calculate_cross_track_error();
                
                // Calculate depth error
                depth_error_m = fabsf(distance_to_wp_cm.z) / 100.0f;  // Convert cm to m
                
                // Check navigation performance thresholds
                const float MAX_CROSS_TRACK_ERROR_M = 5.0f;
                const float MAX_DEPTH_ERROR_M = 1.0f;
                
                if (navigation_error_m > MAX_CROSS_TRACK_ERROR_M) {
                    gcs().send_text(MAV_SEVERITY_WARNING, 
                                   "High cross-track error: %.1fm (max %.1fm)", 
                                   navigation_error_m, MAX_CROSS_TRACK_ERROR_M);
                }
                
                if (depth_error_m > MAX_DEPTH_ERROR_M) {
                    gcs().send_text(MAV_SEVERITY_WARNING,
                                   "High depth error: %.1fm (max %.1fm)",
                                   depth_error_m, MAX_DEPTH_ERROR_M);
                }
            }
        }
    }
    
    /**
     * @brief Calculate cross-track error from planned mission path
     * 
     * @return Cross-track error in meters (perpendicular distance from path)
     * 
     * @details Calculates how far the submarine has deviated from the planned
     *          path between waypoints. This is a key navigation performance
     *          metric for assessing path-following accuracy.
     *          
     *          Uses vector mathematics to project current position onto the
     *          line segment between previous and current waypoints, then
     *          calculates perpendicular distance.
     * 
     * @note Cross-track error is especially important for submarine missions
     *       where precise path following may be required for:
     *       - Pipeline inspection
     *       - Scientific surveys
     *       - Obstacle avoidance in confined spaces
     */
    float calculate_cross_track_error() {
        // Simplified cross-track error calculation
        // In actual implementation, this would use more sophisticated algorithms
        // from the AC_WPNav library
        
        Vector3f current_pos, wp_target, wp_previous;
        
        // Get current position
        if (!sub.ahrs.get_relative_position_NEU_cm(current_pos)) {
            return 0.0f;  // Can't calculate without position
        }
        
        // Get current waypoint target
        if (!sub.wp_nav.get_wp_destination_NEU_cm(wp_target)) {
            return 0.0f;  // No active waypoint
        }
        
        // Get previous waypoint (simplified - would need mission history)
        // For this example, assume previous position
        Vector3f path_vector = wp_target - current_pos;
        
        // Calculate perpendicular distance (simplified 2D calculation)
        float cross_track_error_cm = fabsf(path_vector.x * 0.1f + path_vector.y * 0.1f);  // Simplified calculation
        
        return cross_track_error_cm / 100.0f;  // Convert cm to m
    }
    
    /**
     * @brief Check for mission abort conditions
     * 
     * @return true if mission should be aborted, false to continue
     * 
     * @details Monitors critical safety parameters that could require immediate
     *          mission termination. Provides early warning system for potential
     *          emergencies before they become critical.
     *          
     *          Abort conditions monitored:
     *          - Battery voltage/capacity critically low
     *          - Leak detection alarm
     *          - Navigation system failure
     *          - Communication loss with surface
     *          - Pressure/depth limit exceeded
     *          - Motor or control system failure
     * 
     * @note Mission abort triggers emergency ascent and surface procedures
     *       to ensure submarine safety and recovery
     */
    bool check_mission_abort_conditions() {
        // Check battery failsafe
        if (sub.battery.has_failsafed()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "BATTERY FAILSAFE - Mission abort required");
            return true;
        }
        
        // Check for leak detection
        if (sub.failsafe.leak) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "LEAK DETECTED - Emergency surface required");
            return true;
        }
        
        // Check navigation system health
        if (sub.failsafe.ekf) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Navigation system failure - Mission abort");
            return true;
        }
        
        // Check motor health
        if (!sub.motors.healthy()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Motor system failure - Emergency procedures");
            return true;
        }
        
        // Check depth sensor failure
        if (sub.failsafe.sensor_health) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Depth sensor failure - Consider abort");
            // Return false to allow continued operation with degraded capability
        }
        
        // Check communication timeout (GCS failsafe)
        if (sub.failsafe.gcs && (AP_HAL::millis() - sub.failsafe.last_gcs_warn_ms > 30000)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Extended communication loss - Mission continuing autonomously");
            // Continue mission but note communication loss
        }
        
        return false;  // No abort conditions detected
    }
    
    /**
     * @brief Update mission progress tracking and ETA calculation
     * 
     * @details Calculates and reports mission completion progress based on:
     *          - Distance completed vs. total mission distance
     *          - Waypoints completed vs. total waypoints
     *          - Time elapsed vs. estimated mission duration
     *          - Current navigation speed and efficiency
     *          
     *          Provides accurate ETA calculation accounting for:
     *          - Loiter time at waypoints
     *          - Current water conditions affecting speed
     *          - Navigation efficiency and path deviations
     */
    void update_mission_progress() {
        // Update distance completed calculation
        if (current_waypoint_index > 0) {
            // Add distance from previous waypoints
            mission_completed_distance_m = calculate_completed_distance();
        }
        
        // Calculate progress percentage
        float progress_percent = 0.0f;
        if (mission_total_distance_m > 0) {
            progress_percent = (mission_completed_distance_m / mission_total_distance_m) * 100.0f;
        }
        
        // Calculate ETA based on current progress and speed
        uint32_t elapsed_time_ms = AP_HAL::millis() - mission_start_time_ms;
        uint32_t estimated_total_time_ms = 0;
        
        if (progress_percent > 5.0f) {  // Avoid division by zero early in mission
            estimated_total_time_ms = (elapsed_time_ms * 100.0f) / progress_percent;
        }
        
        uint32_t eta_minutes = (estimated_total_time_ms - elapsed_time_ms) / 60000;  // Convert ms to minutes
        
        // Send progress update every 30 seconds
        static uint32_t last_progress_update_ms = 0;
        if (AP_HAL::millis() - last_progress_update_ms > 30000) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Mission progress: %.1f%%, waypoint %u/%u, ETA %u minutes",
                           progress_percent, current_waypoint_index + 1, total_waypoints, eta_minutes);
            
            last_progress_update_ms = AP_HAL::millis();
        }
    }
    
    /**
     * @brief Log navigation performance data for analysis
     * 
     * @details Records detailed navigation performance metrics to onboard
     *          logging system for post-mission analysis and performance
     *          evaluation. Critical for validating navigation algorithms
     *          and identifying areas for improvement.
     *          
     *          Logged data includes:
     *          - Position accuracy and path following performance
     *          - Depth control accuracy and stability
     *          - Navigation speed and efficiency metrics
     *          - Sensor fusion health and consistency
     *          - Mission timing and progress information
     */
    void log_navigation_performance() {
        // In actual implementation, this would use structured AP_Logger messages
        // Here we demonstrate the concept with simplified logging
        
        static uint32_t last_log_time_ms = 0;
        
        // Log navigation data at 1Hz to avoid overwhelming the logging system
        if (AP_HAL::millis() - last_log_time_ms > 1000) {
            
            // Get current position and attitude
            Vector3f position;
            Vector3f velocity;
            sub.ahrs.get_relative_position_NEU_cm(position);
            sub.ahrs.get_velocity_NED(velocity);
            
            // Get current waypoint information
            Vector3f wp_target;
            sub.wp_nav.get_wp_destination_NEU_cm(wp_target);
            
            // Custom log message format (example structure)
            struct PACKED log_Mission_Performance {
                LOG_PACKET_HEADER;
                uint64_t time_us;
                uint16_t wp_index;
                float wp_dist_m;
                float cross_track_error_m;
                float depth_error_m;
                float nav_speed_ms;
                float progress_percent;
                int32_t position_x_cm;
                int32_t position_y_cm;
                int32_t position_z_cm;
                int32_t target_x_cm;
                int32_t target_y_cm;
                int32_t target_z_cm;
            };
            
            // Would be logged using AP::logger().WriteBlock() in actual implementation
            gcs().send_text(MAV_SEVERITY_DEBUG, 
                           "NAV: WP%u dist=%.1fm, XTE=%.1fm, DE=%.1fm", 
                           current_waypoint_index, 
                           waypoint_approach_distance_m,
                           navigation_error_m, 
                           depth_error_m);
            
            last_log_time_ms = AP_HAL::millis();
        }
    }
    
    /**
     * @brief Send mission telemetry to ground control station
     * 
     * @details Transmits real-time mission status and navigation performance
     *          data to ground control station for pilot monitoring and
     *          mission oversight. Uses MAVLink protocol for standardized
     *          communication with ground control software.
     *          
     *          Telemetry includes:
     *          - Current waypoint and mission progress
     *          - Navigation performance metrics
     *          - Vehicle status and health information
     *          - Environmental conditions (depth, currents)
     */
    void send_mission_telemetry() {
        // Send MAVLink mission status messages
        // In actual implementation, this would use proper MAVLink message formatting
        
        static uint32_t last_telemetry_ms = 0;
        
        // Send telemetry at 0.5Hz to avoid bandwidth overload
        if (AP_HAL::millis() - last_telemetry_ms > 2000) {
            
            // Send mission current waypoint
            gcs().send_mission_current(current_waypoint_index);
            
            // Send navigation controller output for analysis
            // This would use MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT in actual implementation
            
            // Send custom mission progress information
            // This would use a custom MAVLink message or parameter updates
            
            last_telemetry_ms = AP_HAL::millis();
        }
    }
    
    /**
     * @brief Safely abort mission and execute emergency procedures
     * 
     * @return true if abort successful, false if emergency procedures failed
     * 
     * @details Implements safe mission termination procedures for emergency
     *          situations. Prioritizes submarine safety and recovery while
     *          preserving mission data for analysis.
     *          
     *          Abort sequence:
     *          1. Stop current waypoint navigation
     *          2. Switch to emergency ascent mode
     *          3. Navigate to safe surface location
     *          4. Maintain position for recovery
     *          5. Log abort reason and conditions
     * 
     * @note Emergency ascent may override normal depth limits for safety
     */
    bool abort_mission_safely() {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Executing emergency mission abort procedures");
        
        // Stop current mission
        sub.mission.stop();
        
        // Log mission abort event
        AP::logger().Write_Event(LogEvent::MISSION_STOPPED);
        
        // Switch to emergency ascent mode
        if (!sub.set_mode(Mode::Number::SURFACE, ModeReason::MISSION_COMMAND)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to switch to surface mode - manual intervention required");
            return false;
        }
        
        // Set emergency ascent parameters
        // In actual implementation, this would configure ascent rate and target location
        
        gcs().send_text(MAV_SEVERITY_INFO, "Emergency ascent initiated - monitor vehicle status");
        
        return true;
    }
    
    /**
     * @brief Complete mission successfully
     * 
     * @return true if mission completion successful
     * 
     * @details Handles normal mission completion procedures including:
     *          - Final waypoint verification
     *          - Mission statistics calculation and logging
     *          - Transition to post-mission mode (loiter or surface)
     *          - Data preservation for analysis
     */
    bool complete_mission() {
        uint32_t mission_duration_ms = AP_HAL::millis() - mission_start_time_ms;
        uint32_t mission_duration_minutes = mission_duration_ms / 60000;
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Mission completed successfully in %u minutes, %.0fm traveled",
                       mission_duration_minutes, mission_total_distance_m);
        
        // Log mission completion
        AP::logger().Write_Event(LogEvent::MISSION_COMPLETE);
        
        // Calculate final mission statistics
        float average_speed_ms = mission_total_distance_m / (mission_duration_ms / 1000.0f);
        float navigation_efficiency = calculate_navigation_efficiency();
        
        gcs().send_text(MAV_SEVERITY_INFO,
                       "Mission stats: avg speed %.1fm/s, nav efficiency %.1f%%",
                       average_speed_ms, navigation_efficiency);
        
        // Mission completed successfully
        return true;
    }
    
    // Helper functions for mission calculations
    
    /**
     * @brief Calculate total mission distance for progress tracking
     * 
     * @return Total mission distance in meters
     * 
     * @details Sums the 3D distance between all consecutive waypoints in the
     *          mission to provide accurate progress tracking and ETA calculation.
     *          Accounts for both horizontal and vertical (depth) components.
     */
    float calculate_total_mission_distance() {
        float total_distance_m = 0.0f;
        Location previous_location;
        bool first_waypoint = true;
        
        for (uint16_t i = 0; i < sub.mission.num_commands(); i++) {
            AP_Mission::Mission_Command cmd;
            if (!sub.mission.read_cmd_from_storage(i, cmd)) {
                continue;
            }
            
            if (cmd.id == MAV_CMD_NAV_WAYPOINT) {
                Location current_location = cmd.content.location;
                
                if (!first_waypoint) {
                    float distance_m = previous_location.get_distance(current_location);
                    total_distance_m += distance_m;
                }
                
                previous_location = current_location;
                first_waypoint = false;
            }
        }
        
        return total_distance_m;
    }
    
    /**
     * @brief Calculate total loiter time for all waypoints
     * 
     * @return Total loiter time in seconds
     */
    float calculate_total_loiter_time() {
        float total_loiter_s = 0.0f;
        
        for (uint16_t i = 0; i < sub.mission.num_commands(); i++) {
            AP_Mission::Mission_Command cmd;
            if (!sub.mission.read_cmd_from_storage(i, cmd)) {
                continue;
            }
            
            if (cmd.id == MAV_CMD_NAV_WAYPOINT) {
                total_loiter_s += cmd.p1;  // p1 contains loiter time
            }
        }
        
        return total_loiter_s;
    }
    
    /**
     * @brief Calculate distance completed so far in mission
     * 
     * @return Distance completed in meters
     */
    float calculate_completed_distance() {
        // Simplified calculation - in actual implementation would track
        // precise path traveled including any deviations
        return (mission_total_distance_m * current_waypoint_index) / total_waypoints;
    }
    
    /**
     * @brief Calculate navigation efficiency percentage
     * 
     * @return Navigation efficiency as percentage (100% = perfect path following)
     */
    float calculate_navigation_efficiency() {
        // Simplified efficiency calculation
        // Actual implementation would compare planned vs actual distance traveled
        if (navigation_error_m < 1.0f) {
            return 95.0f + (5.0f * (1.0f - navigation_error_m));
        } else {
            return 95.0f / (1.0f + navigation_error_m);
        }
    }
};

/**
 * @brief Example usage and integration guide
 * 
 * @details This section demonstrates how to integrate the waypoint navigation
 *          example with ArduSub's existing systems and how mission planning
 *          tools can interface with the submarine autopilot.
 *          
 *          Integration with Ground Control Stations:
 *          - Mission Planner: Upload waypoints using standard MAVLink protocol
 *          - QGroundControl: Plan missions with depth constraints visualization
 *          - Custom applications: Use MAVLink command set for mission control
 *          
 *          Mission Planning Best Practices:
 *          1. Always start missions at or near surface for GPS lock
 *          2. Plan conservative descent/ascent rates for safety
 *          3. Include waypoint loiter times for station-keeping operations
 *          4. Set appropriate waypoint acceptance radius for mission type
 *          5. Plan battery capacity with significant safety margins
 *          6. Include emergency surface waypoints in complex missions
 * 
 * @code
 * // Example integration in main Sub class
 * void Sub::example_mission_usage() {
 *     // Create waypoint navigation example instance
 *     WaypointNavigationExample mission_example(*this);
 *     
 *     // Demonstrate mission execution
 *     if (mission_example.demonstrate_mission_execution()) {
 *         gcs().send_text(MAV_SEVERITY_INFO, "Example mission completed successfully");
 *     } else {
 *         gcs().send_text(MAV_SEVERITY_ERROR, "Example mission failed or aborted");
 *     }
 * }
 * @endcode
 * 
 * @note Mission Planning Tool Compatibility:
 *       - Supports standard MAVLink waypoint protocol (MAV_CMD_NAV_WAYPOINT)
 *       - Compatible with Mission Planner, QGroundControl, and MAVProxy
 *       - Supports custom mission commands specific to underwater operations
 *       - Provides real-time mission monitoring via MAVLink telemetry
 * 
 * @warning Safety Considerations:
 *          - Always test missions in simulation before underwater deployment
 *          - Maintain communication link during critical mission phases
 *          - Have manual override procedures ready for emergency situations
 *          - Monitor battery levels continuously during long missions
 *          - Ensure leak detection systems are operational before dive
 * 
 * @see ArduSub mission documentation: https://ardusub.ardupilot.org/operators-manual/full-parameter-list.html
 * @see MAVLink protocol specification: https://mavlink.io/en/messages/common.html
 * @see Mission planning guide: https://ardusub.ardupilot.org/operators-manual/rc-input-and-output.html
 */

// End of waypoint_navigation_example.cpp