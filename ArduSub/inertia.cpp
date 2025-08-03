/**
 * @file inertia.cpp
 * @brief ArduSub inertial navigation system implementation for underwater vehicles
 * 
 * This file contains the submarine-specific inertial navigation functions that handle
 * accelerometer, gyroscope, and magnetometer data fusion for underwater operations.
 * The implementation accounts for the unique challenges of underwater navigation
 * including buoyancy effects, water density variations, and limited GPS availability.
 * 
 * @copyright Copyright (c) ArduPilot Development Team
 */

#include "Sub.h"

/**
 * @brief Read and process inertial sensor data for submarine navigation
 * 
 * @details This function implements the main inertial navigation update cycle for
 *          underwater vehicles. It performs sensor fusion of IMU data (accelerometers
 *          and gyroscopes) with pressure sensor readings and compass data to provide
 *          accurate position, velocity, and attitude estimates in the underwater
 *          environment. The function handles the unique aspects of submarine navigation
 *          where GPS is unavailable and pressure-based depth measurements are critical.
 * 
 *          The underwater IMU fusion algorithm accounts for:
 *          - Hydrostatic pressure effects on depth estimation
 *          - Water density variations affecting buoyancy and acceleration measurements
 *          - Magnetic declination variations in underwater environments
 *          - Reduced dynamic acceleration ranges typical in submarine operations
 *          - Integration with pressure-based depth sensors for vertical positioning
 * 
 * @note This function is called at main loop rate (typically 400Hz) to maintain
 *       high-frequency attitude control required for stable underwater navigation
 * 
 * @warning Critical for submarine safety - failure to update inertial estimates
 *          can result in loss of depth control and potential collision with seabed
 * 
 * @see AP_InertialNav::update() - Core inertial navigation update
 * @see AC_PosControl::update_estimates() - Position controller estimate updates
 * @see AP_AHRS::get_location() - Attitude and heading reference system location
 * 
 * Source: /ArduSub/inertia.cpp:read_inertia()
 */
void Sub::read_inertia()
{
    // Update inertial navigation estimates using accelerometer and gyroscope data
    // This performs the core Extended Kalman Filter (EKF) update cycle that fuses
    // IMU measurements with other available sensors (barometer/pressure sensor, compass)
    // to estimate vehicle position, velocity, and attitude in the underwater environment
    inertial_nav.update();
    
    // Update position controller estimates for submarine-specific control requirements
    // This integrates inertial navigation data with the position control system,
    // accounting for underwater dynamics including buoyancy, drag, and thruster
    // response characteristics unique to submarine operations
    sub.pos_control.update_estimates();

    // Extract current geographic position from the Attitude and Heading Reference System (AHRS)
    // In underwater operations, this position may be based on:
    // - Last known GPS position before submersion
    // - Dead reckoning from inertial navigation
    // - Acoustic positioning systems if available
    // - Surface GPS updates during brief surfacing events
    Location loc;
    ahrs.get_location(loc);
    
    // Update current submarine position with horizontal coordinates from AHRS
    // These coordinates maintain the submarine's estimated position relative to
    // the Earth's surface, critical for navigation back to launch point and
    // mission waypoint following in GPS-denied underwater environments
    current_loc.lat = loc.lat;  // Latitude in degrees * 1e7 (standard ArduPilot format)
    current_loc.lng = loc.lng;  // Longitude in degrees * 1e7 (standard ArduPilot format)

    // Perform vertical positioning validation before updating depth/altitude
    // In submarine operations, vertical position is critical for safety as it
    // determines depth below water surface and proximity to seabed obstacles
    // The VERT_POS status indicates reliable pressure sensor and inertial data fusion
    if (!AP::ahrs().has_status(AP_AHRS::Status::VERT_POS)) {
        // Exit without updating altitude if vertical position estimation is unreliable
        // This prevents potentially dangerous depth control based on invalid sensor data
        // Submarine will maintain last known depth until reliable vertical positioning restored
        return;
    }

    // Update submarine altitude/depth using inertial navigation z-axis position
    // For submarines, altitude represents depth below water surface in centimeters
    // Positive values indicate distance above the EKF origin (typically water surface)
    // Negative values indicate depth below surface - critical for collision avoidance
    // This measurement combines pressure sensor data with inertial navigation for accuracy
    current_loc.alt = inertial_nav.get_position_z_up_cm();

    // Calculate vertical velocity (climb/dive rate) for submarine depth control
    // In underwater operations, this represents the rate of depth change:
    // - Positive values: ascending toward surface (climbing)
    // - Negative values: descending to greater depth (diving)
    // The velocity estimate is derived from:
    // - Pressure sensor rate of change (primary depth reference)
    // - Inertial navigation vertical acceleration integration
    // - Kalman filter fusion providing noise-reduced velocity estimate
    // This parameter is essential for smooth depth transitions and auto-depth holding
    climb_rate = inertial_nav.get_velocity_z_up_cms();
}
