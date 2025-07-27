/**
 * @file mode_auto.cpp
 * @brief Autonomous antenna tracking mode implementation for ArduPilot AntennaTracker
 * 
 * This file implements the ModeAuto class which provides intelligent autonomous antenna
 * tracking capabilities. The AUTO mode automatically switches between precise target
 * tracking when valid vehicle telemetry is available and systematic scanning patterns
 * when the target is lost or not yet acquired.
 * 
 * Source: AntennaTracker/mode_auto.cpp
 * 
 * @author ArduPilot Development Team
 * @date 2024
 */

#include "mode.h"

#include "Tracker.h"

/**
 * @brief Main update function for autonomous tracking mode
 * 
 * @details This is the primary control function for AUTO mode that implements intelligent
 *          switching between active target tracking and search scanning behaviors based
 *          on vehicle telemetry availability and configuration parameters.
 * 
 *          The function operates at the main loop rate (typically 50Hz) and makes
 *          real-time decisions about antenna pointing behavior:
 * 
 *          **Autonomous Target Tracking (update_auto):**
 *          - Activated when tracker.vehicle.location_valid is true
 *          - Provides continuous, precise antenna pointing to track moving vehicles
 *          - Uses real-time vehicle position telemetry (GPS coordinates, altitude)
 *          - Calculates optimal bearing and elevation angles with coordinate transformations
 *          - Implements safety distance checking to prevent erratic movement
 *          - Optimizes yaw direction to avoid mechanical gimbal limits
 * 
 *          **Search Scanning (update_scan):**
 *          - Activated when vehicle location is invalid but scanning is enabled
 *          - Executes systematic oscillating search patterns in both yaw and pitch axes
 *          - Configured via auto_opts parameter (bit 0 enables scanning)
 *          - Can also be manually triggered via tracker.target_set flag
 *          - Helps reacquire lost targets or find new vehicles entering the area
 * 
 * @note This function is called every control loop iteration while in AUTO mode
 * @note Requires valid AHRS, GPS, and servo systems for proper operation
 * 
 * @warning Antenna movement is controlled by this function - ensure mechanical limits
 *          are properly configured to prevent hardware damage
 * 
 * **Algorithm Flow:**
 * ```
 * if (valid vehicle telemetry available)
 *     -> Execute precision tracking (update_auto)
 *        - Calculate bearing/distance to vehicle
 *        - Apply coordinate transformations (earth-frame to body-frame)
 *        - Check safety distance limits
 *        - Command servo positions for continuous tracking
 * else if (scanning enabled OR manual target set)
 *     -> Execute search scanning (update_scan)  
 *        - Perform oscillating yaw/pitch movements
 *        - Maintain search patterns within mechanical limits
 *        - Attempt target reacquisition
 * else
 *     -> Hold position (no movement commanded)
 * ```
 * 
 * **Safety Mechanisms:**
 * - Distance-based movement limiting prevents erratic behavior when target too close
 * - Mechanical limit enforcement protects gimbal hardware
 * - Yaw direction optimization prevents gimbal deadlock at ±180° limits
 * - Scan pattern boundaries respect configured pitch_min/pitch_max parameters
 * - Emergency stop capability through mode switching or parameter changes
 * 
 * **Performance Requirements:**
 * - Executes at main loop rate (50Hz typical) for smooth tracking
 * - Must complete within loop time budget to maintain real-time performance
 * - Optimized coordinate transformations minimize computational overhead
 * 
 * **Configuration Dependencies:**
 * - AUTO_OPTIONS parameter controls scanning behavior
 * - DISTANCE_MIN parameter sets minimum tracking distance
 * - YAW_RANGE, PITCH_MIN, PITCH_MAX define mechanical limits
 * - SCAN_SPEED_YAW, SCAN_SPEED_PITCH control search patterns
 * 
 * @see update_auto() for autonomous tracking algorithm details
 * @see update_scan() for search scanning pattern implementation
 * @see Mode::calc_angle_error() for angle calculation algorithms
 * @see Mode::convert_ef_to_bf() for coordinate transformation details
 */
void ModeAuto::update()
{
    // Primary decision logic: Choose between precision tracking and search scanning
    // based on vehicle telemetry validity and configuration parameters
    
    if (tracker.vehicle.location_valid) {
        // Vehicle telemetry is valid - execute precision autonomous tracking
        // This provides continuous, accurate antenna pointing to follow moving vehicles
        // using real-time GPS position, altitude, and velocity data
        update_auto();
        
    } else if (tracker.target_set || (tracker.g.auto_opts.get() & (1 << 0)) != 0) {
        // No valid vehicle location available, but scanning is enabled
        // Execute systematic search patterns to locate or reacquire targets
        
        // Scanning is triggered by either:
        // 1. Manual target flag (tracker.target_set) - operator initiated search
        // 2. AUTO_OPTIONS parameter bit 0 set - automatic scanning enabled
        //    This allows continuous search operation when no telemetry is received
        update_scan();
        
    }
    // If neither condition is met, antenna holds current position
    // This prevents unwanted movement when system is idle or misconfigured
}
