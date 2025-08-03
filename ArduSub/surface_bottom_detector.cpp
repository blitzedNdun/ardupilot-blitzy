/**
 * @file surface_bottom_detector.cpp
 * @brief Submarine surface and bottom detection algorithms for underwater boundary detection
 * 
 * @details This module implements sophisticated algorithms for detecting when a submarine
 *          has reached the water surface or sea bottom. The system uses multiple sensor
 *          inputs and state validation to provide reliable boundary detection for safe
 *          underwater operations.
 * 
 * @author Jacob Walser: jacob@bluerobotics.com
 * 
 * @note Detection algorithms are optimized for submarine operations and account for
 *       underwater dynamics, buoyancy effects, and sensor limitations in marine environments.
 */

#include "Sub.h"

/**
 * @brief Counter to verify sustained contact with sea bottom
 * @details Incremented when bottom detection criteria are met, preventing false triggers
 *          from momentary contact or sensor noise. Reset when bottom criteria are no longer met.
 */
static uint32_t bottom_detector_count = 0;

/**
 * @brief Counter to verify sustained contact with water surface  
 * @details Incremented when surface detection criteria are met, providing debouncing
 *          against wave action and temporary surface breaks during ascent.
 */
static uint32_t surface_detector_count = 0;

/**
 * @brief Current depth measurement from pressure sensor
 * @details Stores the most recent depth reading in centimeters, derived from barometric
 *          pressure measurements. Used for accurate surface detection when depth sensor is available.
 */
static float current_depth = 0;

/**
 * @brief Updates submarine surface and bottom detection status
 * 
 * @details This function implements a comprehensive underwater boundary detection system
 *          that monitors for contact with both the water surface and sea bottom. The
 *          algorithm uses multiple detection strategies based on available sensors and
 *          provides robust filtering to prevent false triggers from transient conditions.
 * 
 * Detection Methods:
 * - Primary: External pressure sensor for accurate depth measurement and surface detection
 * - Fallback: Motor throttle limits combined with velocity analysis for boundary detection
 * - Validation: Sustained contact verification through time-based counters
 * 
 * @note Called at MAIN_LOOP_RATE (typically 400Hz). Future optimization could reduce
 *       update frequency as boundary detection doesn't require high-rate processing.
 * 
 * @warning Only operates when motors are armed to prevent false detections during
 *          pre-flight operations or when submarine is out of water.
 * 
 * @see set_surfaced() for surface state management
 * @see set_bottomed() for bottom contact state management
 * @see SURFACE_DETECTOR_TRIGGER_SEC and BOTTOM_DETECTOR_TRIGGER_SEC in defines.h
 */
void Sub::update_surface_and_bottom_detector()
{
    // Safety check: Only perform detection when motors are armed and submarine is operational
    // This prevents false detections during pre-flight setup or when vehicle is out of water
    if (!motors.armed()) {
        set_surfaced(false);
        set_bottomed(false);
        return;
    }

    // Retrieve current 3D velocity vector in North-East-Down (NED) coordinate frame
    // Z-axis velocity (velocity.z) indicates vertical movement: positive = descending, negative = ascending
    Vector3f velocity;
    UNUSED_RESULT(ahrs.get_velocity_NED(velocity));

    // Determine if submarine is in stable vertical position (not actively ascending/descending)
    // Small velocity threshold (±5cm/s) accounts for sensor noise and minor water movements
    // Stationary condition is required for reliable surface/bottom detection to avoid false triggers
    bool vel_stationary = velocity.z > -0.05 && velocity.z < 0.05;

    // PRIMARY DETECTION METHOD: External pressure sensor available and healthy
    // This provides the most accurate depth measurement for reliable surface detection
    if (ap.depth_sensor_present && sensor_health.depth) {
        
        // Get current depth from barometric pressure sensor (converted to centimeters)
        // Pressure increases with depth, allowing precise underwater position measurement
        current_depth = barometer.get_altitude(); // cm

        // SURFACE DETECTION with hysteresis to prevent oscillation at surface boundary
        if (ap.at_surface) {
            // Already detected as surfaced: add 5cm buffer to prevent rapid state changes
            // from wave action or minor depth fluctuations at surface
            set_surfaced(current_depth > g.surface_depth*0.01 - 0.05);
        } else {
            // Not currently surfaced: use standard surface depth threshold without buffer
            // Surface depth parameter (g.surface_depth) is in millimeters, convert to meters (*0.01)
            set_surfaced(current_depth > g.surface_depth*0.01);
        }

        // BOTTOM DETECTION using motor throttle limits and velocity validation
        if (motors.limit.throttle_lower && vel_stationary) {
            // Bottom detection criteria met:
            // 1. Motor throttle at lower limit (maximum downward thrust)
            // 2. Submarine stationary in vertical axis (not sinking further)
            // This indicates physical contact with sea bottom preventing further descent
            
            // Increment counter to verify sustained bottom contact
            if (bottom_detector_count < ((float)BOTTOM_DETECTOR_TRIGGER_SEC)*MAIN_LOOP_RATE) {
                bottom_detector_count++;
            } else {
                // Sustained contact confirmed after trigger time threshold
                set_bottomed(true);
            }
        } else {
            // Bottom criteria not met: reset detection state
            set_bottomed(false);
        }

        // FALLBACK DETECTION METHOD: No external pressure sensor available
        // Relies on motor throttle limits and velocity estimation for boundary detection
        // Less precise than pressure-based detection but provides essential safety capability
    } else if (vel_stationary) {
        
        // SURFACE DETECTION using motor throttle upper limit
        if (motors.limit.throttle_upper) {
            // Surface detection criteria met:
            // 1. Motor throttle at upper limit (maximum upward thrust)
            // 2. Submarine stationary (cannot ascend further)
            // This indicates buoyancy or surface resistance preventing further ascent
            
            // Use time-based validation to confirm sustained surface contact
            if (surface_detector_count < ((float)SURFACE_DETECTOR_TRIGGER_SEC)*MAIN_LOOP_RATE) {
                surface_detector_count++;
            } else {
                // Sustained surface contact confirmed
                set_surfaced(true);
            }

        } else if (motors.limit.throttle_lower) {
            // BOTTOM DETECTION using motor throttle lower limit
            // Same principle as pressure sensor method but without depth reference
            // Bottom contact indicated by inability to descend despite maximum downward thrust
            
            // Use time-based validation to confirm sustained bottom contact
            if (bottom_detector_count < ((float)BOTTOM_DETECTOR_TRIGGER_SEC)*MAIN_LOOP_RATE) {
                bottom_detector_count++;
            } else {
                // Sustained bottom contact confirmed
                set_bottomed(true);
            }

        } else {
            // Neither throttle limit reached while stationary
            // Submarine is in free water with normal buoyancy control
            set_surfaced(false);
            set_bottomed(false);
        }

    } else {
        // Submarine is actively moving up or down (not stationary)
        // Cannot reliably detect surface/bottom during dynamic vertical movement
        // Reset both detectors to prevent false triggers during maneuvers
        set_surfaced(false);
        set_bottomed(false);
    }
}

/**
 * @brief Sets the submarine surface detection state and manages state transitions
 * 
 * @details This function manages the submarine's surface detection state, handling
 *          transitions between surfaced and submerged conditions. It provides proper
 *          state change logging and counter management for the detection system.
 * 
 * @param[in] at_surface true if submarine is at or above water surface, false if submerged
 * 
 * @note State changes are logged to the flight data recorder for post-mission analysis
 *       and safety compliance. The surface detection counter is reset on each state
 *       change to ensure fresh detection cycles.
 * 
 * @warning Surface detection affects vehicle behavior in various flight modes and
 *          should be called only by validated detection algorithms.
 * 
 * @see LogEvent::SURFACED and LogEvent::NOT_SURFACED for log event definitions
 * @see update_surface_and_bottom_detector() for detection algorithm implementation
 */
void Sub::set_surfaced(bool at_surface)
{
    // Prevent unnecessary processing and logging if state hasn't changed
    // This reduces computational overhead and log file clutter during stable conditions
    if (ap.at_surface == at_surface) {
        return;
    }

    // Update the global surface detection state flag
    // This flag is used throughout the system for mode-specific behavior and safety checks
    ap.at_surface = at_surface;

    // Reset surface detection counter to ensure clean detection cycle
    // Counter will begin fresh accumulation for next potential state change
    surface_detector_count = 0;

    // Log surface state changes for mission analysis and safety compliance
    // These events are critical for understanding submarine operations and troubleshooting
    if (ap.at_surface) {
        LOGGER_WRITE_EVENT(LogEvent::SURFACED);
    } else {
        LOGGER_WRITE_EVENT(LogEvent::NOT_SURFACED);
    }
}

/**
 * @brief Sets the submarine bottom detection state and manages seabed contact transitions
 * 
 * @details This function manages the submarine's bottom detection state, handling
 *          transitions between bottom contact and free-swimming conditions. It ensures
 *          proper logging of seabed interactions and maintains detection system integrity.
 * 
 * @param[in] at_bottom true if submarine is in contact with sea bottom, false if in free water
 * 
 * @note Bottom contact events are critical for submarine safety and are logged for
 *       mission analysis. The detection affects buoyancy control algorithms and may
 *       trigger protective behaviors to prevent damage from excessive bottom pressure.
 * 
 * @warning Bottom detection state influences vehicle control algorithms and safety
 *          systems. Should only be called by validated detection algorithms to prevent
 *          inappropriate mode changes or control responses.
 * 
 * @see LogEvent::BOTTOMED and LogEvent::NOT_BOTTOMED for log event definitions  
 * @see update_surface_and_bottom_detector() for detection algorithm implementation
 */
void Sub::set_bottomed(bool at_bottom)
{
    // Avoid redundant processing and logging when state remains unchanged
    // Prevents excessive log entries during sustained bottom contact or free swimming
    if (ap.at_bottom == at_bottom) {
        return;
    }

    // Update the global bottom detection state flag
    // This flag influences control algorithms, safety systems, and mode-specific behaviors
    ap.at_bottom = at_bottom;

    // Reset bottom detection counter for fresh detection cycle
    // Ensures consistent timing for future bottom contact detection events
    bottom_detector_count = 0;

    // Log bottom state changes for operational analysis and safety monitoring
    // Bottom contact events are crucial for understanding submarine-seabed interactions
    if (ap.at_bottom) {
        LOGGER_WRITE_EVENT(LogEvent::BOTTOMED);
    } else {
        LOGGER_WRITE_EVENT(LogEvent::NOT_BOTTOMED);
    }
}
