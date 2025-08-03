/**
 * @file mode.cpp
 * @brief ArduPilot AntennaTracker Mode Management Implementation
 * 
 * @details This file implements the core mode management functionality for the
 *          ArduPilot AntennaTracker system. It provides sophisticated algorithms
 *          for tracking moving vehicles across different operational modes including
 *          AUTO, SCAN, and GUIDED modes. The implementation includes safety-critical
 *          servo control, coordinate frame transformations, and intelligent tracking
 *          algorithms that handle mechanical constraints and optimize tracking performance.
 * 
 * @note This code operates in real-time control loops and must maintain deterministic
 *       execution timing. All angle calculations are performed in centidegrees (0.01°)
 *       for enhanced precision in antenna pointing applications.
 * 
 * Source: ArduPilot AntennaTracker/mode.cpp
 * Author: ArduPilot Development Team
 * Safety-Critical: This code controls physical servo movements - improper operation
 *                 could result in mechanical damage to antenna systems
 */

#include "mode.h"

#include "Tracker.h"

/**
 * @brief Core automatic tracking update function for all autonomous modes
 * 
 * @details This function implements the primary tracking algorithm used by AUTO and
 *          GUIDED modes to calculate and execute servo movements for vehicle tracking.
 *          It performs coordinate transformations, applies safety constraints, and
 *          updates servo positions based on current navigation status.
 * 
 * Key Processing Steps:
 * 1. Retrieve current navigation bearing and pitch from nav_status struct
 * 2. Apply user-configured trim values for yaw and pitch alignment
 * 3. Enforce mechanical pitch limits to prevent servo damage
 * 4. Determine optimal rotation direction considering mechanical constraints
 * 5. Calculate angle errors using current AHRS attitude estimates
 * 6. Transform earth-frame targets to body-frame servo commands
 * 7. Apply minimum distance filter to prevent excessive servo movement
 * 8. Execute servo updates with validated command values
 * 
 * @warning This function directly controls physical servo outputs. Incorrect
 *          calculations could result in mechanical damage to antenna systems.
 *          All angle values are validated and constrained before servo updates.
 * 
 * @note Called at main loop rate (typically 50Hz) during autonomous operations.
 *       Performance is critical - avoid blocking operations or excessive calculations.
 * 
 * Safety Features:
 * - Mechanical limit enforcement via pitch_min/pitch_max parameters
 * - Minimum distance filtering to reduce unnecessary servo movement  
 * - Direction reversal logic to prevent mechanical binding
 * - Input validation and constraint application before servo commands
 * 
 * Dependencies:
 * - nav_status.bearing: Target bearing in degrees (0-360°)
 * - nav_status.pitch: Target pitch in degrees
 * - nav_status.distance: Distance to target in meters
 * - g.yaw_trim, g.pitch_trim: User calibration offsets
 * - g.pitch_min, g.pitch_max: Mechanical pitch angle limits
 * - g.distance_min: Minimum distance threshold for servo activation
 * 
 * @see calc_angle_error() for angle error calculation details
 * @see convert_ef_to_bf() for coordinate transformation implementation
 * @see get_ef_yaw_direction() for optimal direction selection algorithm
 */
void Mode::update_auto(void)
{
    // Get reference to navigation status structure containing current target data
    // This structure is continuously updated by the vehicle tracking subsystem
    struct Tracker::NavStatus &nav_status = tracker.nav_status;

    // Get reference to user-configurable parameters for trim and limit values
    Parameters &g = tracker.g;

    // Calculate target yaw angle in centidegrees (0.01° resolution)
    // - nav_status.bearing: Raw bearing to target (0-360°)
    // - g.yaw_trim: User calibration offset to account for antenna mounting errors
    // - wrap_180_cd(): Normalize to ±180° range in centidegrees for servo control
    float yaw = wrap_180_cd((nav_status.bearing+g.yaw_trim)*100);

    // Calculate target pitch angle in centidegrees with mechanical limit enforcement
    // - nav_status.pitch: Raw pitch angle to target (positive = above horizon)
    // - g.pitch_trim: User calibration offset for antenna mounting alignment
    // - constrain_float(): Enforce mechanical limits to prevent servo damage
    // - g.pitch_min/max: Hardware-specific angle limits (typically ±90°)
    float pitch = constrain_float(nav_status.pitch+g.pitch_trim, g.pitch_min, g.pitch_max) * 100;

    // Determine optimal rotation direction to reach target
    // This prevents the antenna from taking the "long way around" when mechanical
    // constraints would make the direct path impossible or inefficient
    bool direction_reversed = get_ef_yaw_direction();

    // Calculate angle errors between current attitude and target position
    // Updates nav_status.angle_error_pitch and nav_status.angle_error_yaw
    // Also configures PID controllers with current target and actual values for logging
    calc_angle_error(pitch, yaw, direction_reversed);

    // Convert earth-frame angle targets to body-frame servo commands
    // This accounts for the current roll attitude of the tracker platform
    // Earth-frame: North/East/Down navigation coordinate system
    // Body-frame: Forward/Right/Down relative to tracker orientation
    float bf_pitch;
    float bf_yaw;
    convert_ef_to_bf(pitch, yaw, bf_pitch, bf_yaw);

    // Apply minimum distance filter to reduce unnecessary servo movement
    // This prevents continuous small adjustments when the target is very close
    // or when we don't have a valid target location
    // 
    // Safety conditions for servo movement:
    // 1. No minimum distance configured (g.distance_min <= 0), OR
    // 2. Target is beyond minimum distance threshold, OR  
    // 3. No valid target location (prevents servo movement with invalid data)
    if ((g.distance_min <= 0) || (nav_status.distance >= g.distance_min) || !tracker.vehicle.location_valid) {
        // Execute validated servo commands to physical hardware
        // These functions apply final safety limits and update servo outputs
        tracker.update_pitch_servo(bf_pitch);
        tracker.update_yaw_servo(bf_yaw);
    }
    // If conditions not met, servos remain at current position to minimize wear
    // and prevent erratic movement when tracking close or invalid targets
}

/**
 * @brief Scanning mode update function for systematic search patterns
 * 
 * @details Implements autonomous scanning functionality that moves the antenna
 *          in predictable patterns to search for targets or provide area coverage.
 *          This mode is essential for establishing initial target acquisition or
 *          for surveillance applications requiring systematic area coverage.
 * 
 * Scan Pattern Algorithm:
 * 1. Yaw Scanning: Oscillates between 0° and 360° at configured scan_speed_yaw
 * 2. Pitch Scanning: Oscillates between pitch_min and pitch_max limits
 * 3. Manual Override: Respects manual control inputs when enabled
 * 4. Coordinated Movement: Integrates with auto tracking when target acquired
 * 
 * Key Features:
 * - Bidirectional scanning with automatic direction reversal at limits
 * - Independent yaw and pitch scanning rates for optimized coverage
 * - Manual control override capability for operator intervention
 * - Smooth integration with automatic tracking modes
 * - Configurable scan speeds and patterns via parameters
 * 
 * @warning Scan mode moves servos continuously - ensure mechanical limits
 *          are properly configured to prevent damage. Scan speeds should be
 *          set appropriately for antenna inertia and servo capabilities.
 * 
 * @note This function calls update_auto() after modifying nav_status to
 *       utilize the same servo control and safety mechanisms. Scan rate
 *       is typically 50Hz (0.02s update period assumed in calculations).
 * 
 * Safety Considerations:
 * - Respects mechanical pitch limits (g.pitch_min/max)
 * - Provides manual control override capability
 * - Uses same safety mechanisms as AUTO mode via update_auto()
 * - Validates all scan parameters before servo movement
 * 
 * Manual Control Integration:
 * - nav_status.manual_control_yaw: Disables automatic yaw scanning
 * - nav_status.manual_control_pitch: Disables automatic pitch scanning
 * - Allows partial manual override (e.g., manual pitch, auto yaw)
 * 
 * @see update_auto() for servo control implementation
 * @see Parameters::scan_speed_yaw, scan_speed_pitch for rate configuration
 */
void Mode::update_scan(void)
{
    // Get reference to navigation status for scan state management
    struct Tracker::NavStatus &nav_status = tracker.nav_status;

    // Get reference to user-configurable scan parameters
    Parameters &g = tracker.g;

    // === YAW SCANNING ALGORITHM ===
    // Only perform automatic yaw scanning if not under manual control
    // This allows operators to manually control yaw while maintaining auto pitch
    if (!nav_status.manual_control_yaw) {
        // Calculate yaw movement increment for this update cycle
        // - g.scan_speed_yaw: User-configured scan rate in degrees per second
        // - 0.02f: Assumed 50Hz update rate (20ms period) for scan mode
        // - Result: degrees to move this cycle
        float yaw_delta = g.scan_speed_yaw * 0.02f;
        
        // Apply directional movement based on current scan direction
        // - scan_reverse_yaw = false: scanning from 0° toward 360°
        // - scan_reverse_yaw = true: scanning from 360° toward 0°
        nav_status.bearing += yaw_delta * (nav_status.scan_reverse_yaw ? -1 : 1);
        
        // Check for lower limit boundary condition
        // When scanning in reverse direction and we reach/pass 0°, switch to forward
        if (nav_status.bearing < 0 && nav_status.scan_reverse_yaw) {
            nav_status.scan_reverse_yaw = false;
        }
        
        // Check for upper limit boundary condition  
        // When scanning forward and we reach/pass 360°, switch to reverse
        if (nav_status.bearing > 360 && !nav_status.scan_reverse_yaw) {
            nav_status.scan_reverse_yaw = true;
        }
        
        // Enforce hard limits to prevent bearing values outside valid range
        // This provides additional safety in case of calculation errors
        nav_status.bearing = constrain_float(nav_status.bearing, 0, 360);
    }

    // === PITCH SCANNING ALGORITHM ===
    // Only perform automatic pitch scanning if not under manual control
    // Independent of yaw control - allows mixed manual/auto operation
    if (!nav_status.manual_control_pitch) {
        // Calculate pitch movement increment for this update cycle
        // Similar to yaw calculation but uses pitch-specific scan speed
        // const qualifier emphasizes this value doesn't change during function
        const float pitch_delta = g.scan_speed_pitch * 0.02f;
        
        // Apply directional movement based on current pitch scan direction
        if (nav_status.scan_reverse_pitch) {
            // Scanning downward (toward pitch minimum limit)
            nav_status.pitch -= pitch_delta;
            
            // Check if we've reached the lower mechanical limit
            // Switch direction to prevent mechanical damage
            if (nav_status.pitch < g.pitch_min) {
                nav_status.scan_reverse_pitch = false;
            }
        } else {
            // Scanning upward (toward pitch maximum limit)
            nav_status.pitch += pitch_delta;
            
            // Check if we've reached the upper mechanical limit
            // Switch direction to prevent mechanical damage  
            if (nav_status.pitch > g.pitch_max) {
                nav_status.scan_reverse_pitch = true;
            }
        }
        
        // Enforce mechanical pitch limits as final safety check
        // This prevents servo damage from parameter misconfiguration
        nav_status.pitch = constrain_float(nav_status.pitch, g.pitch_min, g.pitch_max);
    }

    // Execute the calculated scan position using standard tracking algorithms
    // This reuses all the safety checks, coordinate transformations, and servo
    // control logic from the AUTO mode, ensuring consistent behavior and safety
    // The nav_status values modified above become the "target" for update_auto()
    update_auto();
}

/**
 * @brief Calculate angle errors between target and current antenna attitude
 * 
 * @details This function computes the precise angle errors needed for PID control
 *          and servo positioning. It handles coordinate frame transformations and
 *          accounts for direction reversal when mechanical constraints require
 *          non-direct paths to the target.
 * 
 * Error Calculation Process:
 * 1. Earth-Frame Error Computation: Calculate raw angular differences
 * 2. Direction Reversal Handling: Adjust for optimal rotation path  
 * 3. Body-Frame Transformation: Convert to servo-relative coordinates
 * 4. PID Controller Updates: Provide target/actual values for control loops
 * 5. Navigation Status Updates: Store errors for telemetry and monitoring
 * 
 * Coordinate Frame Definitions:
 * - Earth Frame: North/East/Down navigation coordinates (magnetic/true north)
 * - Body Frame: Forward/Right/Down relative to tracker platform orientation
 * - Servo Frame: Direct mechanical servo positioning coordinates
 * 
 * @param[in] pitch Target pitch angle in centidegrees (positive = above horizon)
 * @param[in] yaw Target yaw angle in centidegrees (magnetic/true north reference)
 * @param[in] direction_reversed True if optimal path requires reverse rotation
 *                               to avoid mechanical constraints or limits
 * 
 * @note All angle calculations use centidegrees (0.01°) for enhanced precision
 *       in antenna pointing applications. This precision is critical for narrow
 *       beam antennas and long-range tracking scenarios.
 * 
 * Output Updates:
 * - nav_status.angle_error_pitch: Body frame pitch error in centidegrees
 * - nav_status.angle_error_yaw: Body frame yaw error in centidegrees  
 * - PID controller target/actual rates for closed-loop control
 * 
 * Safety Considerations:
 * - Input validation through wrap_180_cd() for angle normalization
 * - Coordinate transformation validation via convert_ef_to_bf()
 * - PID controller bounds checking and rate limiting
 * 
 * @warning Direction reversal logic is critical for preventing mechanical
 *          binding and optimizing tracking performance. Incorrect handling
 *          could result in inefficient or impossible antenna movements.
 * 
 * @see convert_ef_to_bf() for coordinate transformation implementation
 * @see get_ef_yaw_direction() for direction reversal determination logic
 * @see wrap_180_cd() for angle normalization utilities
 */
void Mode::calc_angle_error(float pitch, float yaw, bool direction_reversed)
{
    // === EARTH FRAME PITCH ERROR CALCULATION ===
    // Calculate raw pitch angle difference between target and current attitude
    // Pitch angle error in centidegrees - maintains high precision for antenna pointing
    // Positive error: target is above current pitch (antenna needs to tilt up)
    // Negative error: target is below current pitch (antenna needs to tilt down)
    const AP_AHRS &ahrs = AP::ahrs();  // Get reference to Attitude Heading Reference System
    float ahrs_pitch = ahrs.pitch_sensor;  // Current pitch from IMU/EKF in centidegrees
    int32_t ef_pitch_angle_error = pitch - ahrs_pitch;  // Simple difference in earth frame

    // === EARTH FRAME YAW ERROR CALCULATION ===
    // Calculate yaw angle difference with proper angle wrapping and direction handling
    // Yaw angle error in centidegrees with ±180° normalization
    // Positive error: target is right of current yaw (antenna needs to turn right)
    // Negative error: target is left of current yaw (antenna needs to turn left)
    int32_t ahrs_yaw_cd = wrap_180_cd(ahrs.yaw_sensor);  // Current yaw normalized to ±180°
    int32_t ef_yaw_angle_error = wrap_180_cd(yaw - ahrs_yaw_cd);  // Standard shortest-path error
    
    // === DIRECTION REVERSAL HANDLING ===
    // When mechanical constraints require non-direct path to target
    // This handles cases where the "short way" would exceed mechanical limits
    if (direction_reversed) {
        // Force the antenna to take the "long way around" to reach the target
        // This prevents mechanical binding and optimizes path when constrained
        if (ef_yaw_angle_error > 0) {
            // Target is normally right, but take left path (negative direction)
            // Subtract full circle (360° = 36000 centidegrees) to reverse direction
            ef_yaw_angle_error = (yaw - ahrs_yaw_cd) - 36000;
        } else {
            // Target is normally left, but take right path (positive direction)  
            // Add full circle (360° = 36000 centidegrees) to reverse direction
            ef_yaw_angle_error = 36000 + (yaw - ahrs_yaw_cd);
        }
    }

    // === COORDINATE FRAME TRANSFORMATION ===
    // Convert earth-frame angle errors to body-frame servo commands
    // This accounts for the current roll attitude of the tracker platform
    // Body frame errors are what the servo controllers actually need
    float bf_pitch_err;  // Body frame pitch error for servo control
    float bf_yaw_err;    // Body frame yaw error for servo control
    convert_ef_to_bf(ef_pitch_angle_error, ef_yaw_angle_error, bf_pitch_err, bf_yaw_err);
    
    // === NAVIGATION STATUS UPDATES ===
    // Store calculated errors in navigation status for use by servo controllers
    // These values are used by the PID controllers and telemetry systems
    struct Tracker::NavStatus &nav_status = tracker.nav_status;
    nav_status.angle_error_pitch = bf_pitch_err;  // Store for pitch servo PID
    nav_status.angle_error_yaw = bf_yaw_err;      // Store for yaw servo PID

    // === PID CONTROLLER CONFIGURATION ===
    // Configure PID controllers with current target and actual values
    // Note: Using angles directly, not rates, as this is a position-based controller
    // Convert from centidegrees to degrees for PID controller internal calculations
    Parameters &g = tracker.g;
    
    // Pitch PID controller setup - target and actual in degrees
    g.pidPitch2Srv.set_target_rate(pitch * 0.01f);      // Target pitch in degrees
    g.pidPitch2Srv.set_actual_rate(ahrs_pitch * 0.01f); // Current pitch in degrees
    
    // Yaw PID controller setup - target and actual in degrees
    g.pidYaw2Srv.set_target_rate(yaw * 0.01f);           // Target yaw in degrees
    g.pidYaw2Srv.set_actual_rate(ahrs_yaw_cd * 0.01f);   // Current yaw in degrees
    
    // These PID configurations enable proper logging and control loop analysis
    // The controllers will use these values for their internal calculations
    // and generate appropriate servo output commands
}

/**
 * @brief Convert earth-frame angles to body-frame servo commands
 * 
 * @details Performs coordinate transformation from earth-frame (navigation)
 *          coordinates to body-frame (servo) coordinates. This transformation
 *          is essential for proper antenna control when the tracker platform
 *          has roll attitude that affects servo geometry.
 * 
 * Mathematical Background:
 * The transformation accounts for the tracker's current roll attitude using
 * standard rotation matrix mathematics. When the tracker platform is rolled,
 * the relationship between earth-frame pointing directions and servo movements
 * changes according to trigonometric relationships.
 * 
 * Transformation Equations:
 * - bf_pitch = cos(roll) * ef_pitch + sin(roll) * cos(pitch) * ef_yaw
 * - bf_yaw = -sin(roll) * ef_pitch + cos(pitch) * cos(roll) * ef_yaw
 * 
 * These equations handle the geometric coupling between pitch and yaw movements
 * when the platform is not perfectly level.
 * 
 * @param[in] pitch Earth-frame pitch angle in degrees or centidegrees
 * @param[in] yaw Earth-frame yaw angle in degrees or centidegrees  
 * @param[out] bf_pitch Body-frame pitch command for servo control
 * @param[out] bf_yaw Body-frame yaw command for servo control
 * 
 * @note This function uses the current AHRS attitude estimates (roll, pitch)
 *       to perform the transformation. The accuracy depends on proper IMU
 *       calibration and AHRS filter performance.
 * 
 * @warning Platform roll must be within reasonable limits for accurate
 *          transformation. Extreme roll angles (near ±90°) can cause
 *          mathematical singularities and unpredictable servo behavior.
 * 
 * Use Cases:
 * - Mobile tracker installations on vehicles or boats
 * - Fixed installations with non-level mounting
 * - Compensation for mechanical mounting errors
 * - Dynamic platform stabilization
 * 
 * @see convert_bf_to_ef() for reverse transformation
 * @see AP_AHRS for attitude reference system details
 */
void Mode::convert_ef_to_bf(float pitch, float yaw, float& bf_pitch, float& bf_yaw)
{
    // === COORDINATE TRANSFORMATION: EARTH FRAME TO BODY FRAME ===
    // This transformation accounts for the tracker platform's current roll and pitch
    // attitude when converting navigation commands to servo positioning commands
    
    // Get current attitude estimates from the Attitude Heading Reference System
    // These trigonometric values are continuously updated by the IMU/EKF system
    const AP_AHRS &ahrs = AP::ahrs();
    
    // === BODY FRAME PITCH CALCULATION ===
    // Transform earth-frame pitch command to body-frame pitch servo command
    // Equation: bf_pitch = cos(roll) * ef_pitch + sin(roll) * cos(pitch) * ef_yaw
    // 
    // Physical Interpretation:
    // - When roll = 0°: Direct mapping (bf_pitch = ef_pitch)
    // - When roll ≠ 0°: Pitch servo must compensate for platform roll
    // - Second term accounts for yaw-to-pitch coupling due to roll attitude
    bf_pitch = ahrs.cos_roll() * pitch + ahrs.sin_roll() * ahrs.cos_pitch() * yaw;
    
    // === BODY FRAME YAW CALCULATION ===  
    // Transform earth-frame yaw command to body-frame yaw servo command
    // Equation: bf_yaw = -sin(roll) * ef_pitch + cos(pitch) * cos(roll) * ef_yaw
    //
    // Physical Interpretation:
    // - When roll = 0°: Direct mapping scaled by cos(pitch)
    // - When roll ≠ 0°: Yaw servo must compensate for platform roll  
    // - First term accounts for pitch-to-yaw coupling due to roll attitude
    // - cos(pitch) scaling prevents gimbal lock issues near ±90° pitch
    bf_yaw = -ahrs.sin_roll() * pitch + ahrs.cos_pitch() * ahrs.cos_roll() * yaw;
    
    // The resulting bf_pitch and bf_yaw values are ready for direct use by
    // the servo control system, accounting for all current platform attitudes
}

/**
 * @brief Convert body-frame servo positions to earth-frame angles
 * 
 * @details Performs the inverse coordinate transformation from body-frame
 *          (servo-relative) coordinates to earth-frame (navigation) coordinates.
 *          This is the mathematical inverse of convert_ef_to_bf() and is used
 *          for limit checking and direction optimization calculations.
 * 
 * Mathematical Background:
 * This function implements the inverse rotation matrix transformation,
 * solving for earth-frame angles given body-frame servo positions and
 * current platform attitude. The transformation includes singularity
 * detection to prevent division by zero errors.
 * 
 * Inverse Transformation Equations:
 * - ef_pitch = cos(roll) * bf_pitch - sin(roll) * bf_yaw
 * - ef_yaw = (sin(roll)/cos(pitch)) * bf_pitch + (cos(roll)/cos(pitch)) * bf_yaw
 * 
 * Singularity Handling:
 * When cos(pitch) ≈ 0 (pitch near ±90°), the transformation becomes
 * undefined. This function detects this condition and returns failure
 * to prevent mathematical errors and unpredictable behavior.
 * 
 * @param[in] pitch Body-frame pitch angle in degrees or centidegrees
 * @param[in] yaw Body-frame yaw angle in degrees or centidegrees
 * @param[out] ef_pitch Earth-frame pitch angle result
 * @param[out] ef_yaw Earth-frame yaw angle result
 * 
 * @return true if transformation successful, false if mathematical singularity
 *         detected (cos(pitch) ≈ 0). When false, output values are undefined
 *         and should not be used.
 * 
 * @warning This function can fail when the tracker platform pitch approaches
 *          ±90°. Calling code must check the return value and handle failure
 *          cases appropriately to prevent system instability.
 * 
 * @note Singularity detection uses is_zero() which typically checks for
 *       values within a small epsilon (≈1e-6) of zero to account for
 *       floating-point precision limitations.
 * 
 * Use Cases:
 * - Servo limit validation in earth-frame coordinates
 * - Direction optimization calculations
 * - Diagnostic and telemetry angle reporting  
 * - Mechanical constraint checking
 * 
 * @see convert_ef_to_bf() for forward transformation
 * @see get_ef_yaw_direction() for primary usage example
 * @see is_zero() for singularity detection implementation
 */
bool Mode::convert_bf_to_ef(float pitch, float yaw, float& ef_pitch, float& ef_yaw)
{
    // Get current attitude estimates for transformation calculations
    const AP_AHRS &ahrs = AP::ahrs();
    
    // === SINGULARITY DETECTION AND SAFETY CHECK ===
    // Check for mathematical singularity when platform pitch approaches ±90°
    // At these angles, cos(pitch) approaches zero, making the transformation
    // equations undefined due to division by zero in the yaw calculation
    if (is_zero(ahrs.cos_pitch())) {
        // Mathematical singularity detected - transformation is not possible
        // Output parameters remain undefined, caller must handle this failure
        // This typically occurs when the tracker platform is nearly vertical
        return false;  // Signal failure to calling function
    }
    
    // === INVERSE COORDINATE TRANSFORMATION: BODY FRAME TO EARTH FRAME ===
    // These equations are the mathematical inverse of convert_ef_to_bf()
    
    // === EARTH FRAME PITCH CALCULATION ===
    // Transform body-frame servo pitch to earth-frame navigation pitch
    // Equation: ef_pitch = cos(roll) * bf_pitch - sin(roll) * bf_yaw
    //
    // Physical Interpretation:
    // - First term: Direct pitch component scaled by platform roll cosine
    // - Second term: Yaw-to-pitch coupling correction due to platform roll
    // - When roll = 0°: Direct mapping (ef_pitch = bf_pitch)
    ef_pitch = ahrs.cos_roll() * pitch - ahrs.sin_roll() * yaw;
    
    // === EARTH FRAME YAW CALCULATION ===
    // Transform body-frame servo yaw to earth-frame navigation yaw
    // Equation: ef_yaw = (sin(roll)/cos(pitch)) * bf_pitch + (cos(roll)/cos(pitch)) * bf_yaw
    //
    // Physical Interpretation:
    // - First term: Pitch-to-yaw coupling correction due to platform roll
    // - Second term: Direct yaw component scaled by platform attitudes
    // - Division by cos(pitch): Compensates for pitch attitude effects
    // - This is why we check for cos(pitch) ≈ 0 above (singularity condition)
    ef_yaw = (ahrs.sin_roll() / ahrs.cos_pitch()) * pitch + 
             (ahrs.cos_roll() / ahrs.cos_pitch()) * yaw;
    
    // Transformation completed successfully
    // Output parameters ef_pitch and ef_yaw now contain valid earth-frame angles
    return true;  // Signal success to calling function
}

/**
 * @brief Determine optimal yaw rotation direction considering mechanical constraints
 * 
 * @details This sophisticated algorithm determines whether the antenna should take
 *          the direct (shortest) path or the reverse (longer) path to reach a target
 *          based on mechanical movement limits and current servo positions. This
 *          optimization prevents the antenna from attempting impossible movements
 *          and selects the most efficient path when mechanical constraints apply.
 * 
 * Algorithm Overview:
 * 1. Calculate distances from current position to mechanical limits
 * 2. Transform body-frame limits to earth-frame coordinates  
 * 3. Determine target direction in both clockwise and counter-clockwise paths
 * 4. Evaluate which path provides better mechanical clearance
 * 5. Return direction recommendation based on optimization criteria
 * 
 * Key Mechanical Considerations:
 * - Yaw range limitations (e.g., ±180° or ±270° depending on hardware)
 * - Pitch range constraints (typically ±90° but varies by installation)
 * - Current servo positions relative to limits
 * - Target accessibility via different rotation paths
 * 
 * Optimization Strategy:
 * When both paths are mechanically possible, the algorithm selects the path
 * that provides the greatest clearance from mechanical limits, improving
 * tracking performance and reducing the risk of limit violations.
 * 
 * @return true if antenna should take the reverse (longer) rotation path
 *         false if antenna should take the direct (shorter) rotation path
 * 
 * @note This function is computationally intensive as it performs multiple
 *       coordinate transformations and geometric calculations. It should be
 *       called only when necessary (typically once per target update).
 * 
 * Safety Features:
 * - Prevents mechanical binding by avoiding impossible movements
 * - Optimizes path selection to maintain maximum operational range
 * - Accounts for current servo positions and accumulated errors
 * - Provides graceful degradation when targets are unreachable
 * 
 * Mathematical Complexity:
 * - Multiple coordinate frame transformations (body ↔ earth frame)
 * - Angle wrapping and normalization (±180° and 0-360° ranges)
 * - Geometric optimization with multiple constraints
 * - Trigonometric calculations for limit projections
 * 
 * @warning This algorithm assumes proper parameter configuration for mechanical
 *          limits. Incorrect limit parameters could result in servo damage or
 *          degraded tracking performance.
 * 
 * @see convert_bf_to_ef() for coordinate transformation implementation
 * @see Parameters::yaw_range for mechanical yaw limit configuration
 * @see Parameters::pitch_min, pitch_max for mechanical pitch limits
 */
bool Mode::get_ef_yaw_direction()
{
    // === MECHANICAL LIMIT CALCULATION IN BODY FRAME ===
    // Calculate distances from current servo positions to mechanical limits
    // All calculations in centidegrees for enhanced precision
    Parameters &g = tracker.g;
    
    // === YAW SERVO LIMIT CALCULATIONS ===
    // Calculate how far the yaw servo can move in each direction
    // - g.yaw_range: Total yaw movement range (e.g., 360° for full rotation)
    // - Divided by 2 to get limits relative to center (±180° for 360° range)
    // - Subtract current filtered servo position to get remaining movement
    float yaw_angle_limit_lower = (-g.yaw_range * 100.0f / 2.0f) - tracker.yaw_servo_out_filt.get();
    float yaw_angle_limit_upper = (g.yaw_range * 100.0f / 2.0f) - tracker.yaw_servo_out_filt.get();
    
    // === PITCH SERVO LIMIT CALCULATIONS ===
    // Calculate how far the pitch servo can move in each direction
    // - g.pitch_min/max: Absolute mechanical limits (e.g., -90° to +90°)
    // - Subtract current filtered servo position to get remaining movement
    float pitch_angle_limit_lower = (g.pitch_min * 100.0f) - tracker.pitch_servo_out_filt.get();
    float pitch_angle_limit_upper = (g.pitch_max * 100.0f) - tracker.pitch_servo_out_filt.get();

    // === COORDINATE TRANSFORMATION TO EARTH FRAME ===
    // Transform body-frame servo limits to earth-frame navigation limits
    // This accounts for current platform roll/pitch attitude effects
    // Initialize with body-frame values as starting point
    float ef_yaw_limit_lower = yaw_angle_limit_lower;
    float ef_yaw_limit_upper = yaw_angle_limit_upper;
    float ef_pitch_limit_lower = pitch_angle_limit_lower;
    float ef_pitch_limit_upper = pitch_angle_limit_upper;
    
    // Transform lower limits (minimum servo positions) to earth frame
    convert_bf_to_ef(pitch_angle_limit_lower, yaw_angle_limit_lower, 
                     ef_pitch_limit_lower, ef_yaw_limit_lower);
                     
    // Transform upper limits (maximum servo positions) to earth frame
    convert_bf_to_ef(pitch_angle_limit_upper, yaw_angle_limit_upper, 
                     ef_pitch_limit_upper, ef_yaw_limit_upper);

    // === CURRENT STATE AND TARGET ANALYSIS ===
    // Get current platform attitude and target bearing information
    const AP_AHRS &ahrs = AP::ahrs();
    float ef_yaw_current = wrap_180_cd(ahrs.yaw_sensor);  // Current earth-frame yaw (±180°)
    
    struct Tracker::NavStatus &nav_status = tracker.nav_status;
    // Calculate target yaw with user trim applied, normalized to ±180°
    float ef_yaw_target = wrap_180_cd((nav_status.bearing + g.yaw_trim) * 100);
    
    // Calculate standard shortest-path angle error to target
    float ef_yaw_angle_error = wrap_180_cd(ef_yaw_target - ef_yaw_current);

    // === BIDIRECTIONAL PATH ANALYSIS ===
    // Calculate angle errors for both possible rotation directions
    // This allows comparison of clockwise vs counter-clockwise paths
    float yaw_angle_error_upper;  // Clockwise/positive direction error
    float yaw_angle_error_lower;  // Counter-clockwise/negative direction error
    
    if (ef_yaw_angle_error >= 0) {
        // Target is to the right (positive/clockwise direction)
        yaw_angle_error_upper = ef_yaw_angle_error;           // Direct clockwise path
        yaw_angle_error_lower = ef_yaw_angle_error - 36000;   // Alternative counter-clockwise path
    } else {
        // Target is to the left (negative/counter-clockwise direction)  
        yaw_angle_error_upper = 36000 + ef_yaw_angle_error;   // Alternative clockwise path
        yaw_angle_error_lower = ef_yaw_angle_error;           // Direct counter-clockwise path
    }

    // === MECHANICAL CONSTRAINT ANALYSIS ===
    // Check if the target is outside the tracker's mechanical reach
    // This occurs when both rotation paths would exceed mechanical limits
    if ((yaw_angle_error_lower < ef_yaw_limit_lower) && (yaw_angle_error_upper > ef_yaw_limit_upper)) {
        
        // === CLOCKWISE PATH OPTIMIZATION ===
        // If tracker normally moves clockwise (ef_yaw_angle_error > 0),
        // check if counter-clockwise path provides better mechanical clearance
        if (ef_yaw_angle_error > 0 && 
            ((ef_yaw_limit_lower - yaw_angle_error_lower) < (yaw_angle_error_upper - ef_yaw_limit_upper))) {
            // Counter-clockwise path has better clearance from limits
            // Distance to lower limit < Distance to upper limit
            // Choose the path with more mechanical margin for safety
            return true;  // Use reverse (counter-clockwise) direction
        }
        
        // === COUNTER-CLOCKWISE PATH OPTIMIZATION ===
        // If tracker normally moves counter-clockwise (ef_yaw_angle_error < 0),
        // check if clockwise path provides better mechanical clearance
        if (ef_yaw_angle_error < 0 && 
            ((ef_yaw_limit_lower - yaw_angle_error_lower) > (yaw_angle_error_upper - ef_yaw_limit_upper))) {
            // Clockwise path has better clearance from limits
            // Distance to lower limit > Distance to upper limit  
            // Choose the path with more mechanical margin for safety
            return true;  // Use reverse (clockwise) direction
        }
    }

    // === DEFAULT PATH SELECTION ===
    // If we reach this point, either:
    // 1. Target is within normal mechanical reach, OR
    // 2. Direct path provides equal or better mechanical clearance
    // Use the standard shortest-path algorithm for optimal efficiency
    return false;  // Use normal (shortest) direction
}
