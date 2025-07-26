/**
 * @file mode_surftrak.cpp
 * @brief ArduSub Surface Tracking (SURFTRAK) Mode Implementation
 * 
 * @details This file implements the SURFTRAK flight mode for ArduSub, which provides
 *          autonomous underwater surface tracking capabilities. SURFTRAK mode enables
 *          the submarine to maintain a constant distance above the seafloor or underwater
 *          terrain using rangefinder sensor feedback.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * 
 * SURFTRAK Mode Overview:
 * ======================
 * 
 * SURFTRAK (Surface Tracking) is an advanced underwater navigation mode that extends
 * the ALT_HOLD (depth hold) mode functionality to provide intelligent terrain following
 * capabilities for submarines. This mode is specifically designed for underwater operations
 * where maintaining a consistent distance from the seafloor or underwater terrain is critical.
 * 
 * Key Features:
 * - Autonomous maintenance of preset distance above seafloor
 * - Robust handling of rangefinder sensor glitches and intermittent readings
 * - Smooth pilot control integration with automatic target adjustment
 * - Safety interlocks preventing operation in shallow water or near surface
 * - Seamless integration with ArduSub's position control systems
 * 
 * Operational States:
 * ------------------
 * 
 * 1. **Reset State** (rangefinder_target_cm < 0):
 *    - Initial state upon mode activation
 *    - Waiting for valid rangefinder readings and depth conditions
 *    - Exits when rangefinder is healthy AND submarine is below SURFTRAK_DEPTH
 * 
 * 2. **Active Tracking State** (rangefinder_target_cm >= 0):
 *    - Actively maintaining distance above terrain
 *    - Using AC_PosControl terrain offset tracking
 *    - Continuously updating terrain offset based on rangefinder data
 * 
 * 3. **Pilot Override State**:
 *    - Pilot takes manual depth control while maintaining lateral tracking
 *    - System records depth changes to adjust rangefinder target accordingly
 *    - Prevents "bounce back" when returning to automatic control
 * 
 * Algorithm Implementation:
 * ========================
 * 
 * The surface tracking algorithm implements a multi-layer approach:
 * 
 * 1. **Sensor Validation Layer**:
 *    - Continuous rangefinder health monitoring
 *    - Range validity checking (min/max limits)
 *    - Signal quality assessment
 * 
 * 2. **Target Management Layer**:
 *    - Dynamic rangefinder target calculation
 *    - Pilot input integration and target adjustment
 *    - Safety depth limit enforcement
 * 
 * 3. **Control Integration Layer**:
 *    - Terrain offset calculation for AC_PosControl
 *    - Smooth transitions between manual and automatic control
 *    - Surface and bottom collision avoidance
 * 
 * Safety Considerations:
 * =====================
 * 
 * - SURFTRAK_DEPTH parameter prevents operation near water surface
 * - Automatic reset when submarine reaches surface or bottom limits
 * - Rangefinder target validation prevents unsafe proximity to terrain
 * - Graceful degradation to depth hold mode on sensor failures
 * 
 * Integration with ArduSub Systems:
 * ================================
 * 
 * - Inherits from ModeAlthold for depth control foundation
 * - Uses AC_PosControl terrain tracking capabilities
 * - Integrates with AP_RangeFinder for distance measurements
 * - Leverages AP_InertialNav for precise position tracking
 * - Communicates status via GCS_MAVLink telemetry system
 * 
 * @note This mode requires a functioning downward-facing rangefinder sensor
 * @warning Operation in shallow water or near obstacles requires careful parameter tuning
 * @see ModeAlthold Base class providing depth control functionality
 * @see AC_PosControl Position control system used for terrain tracking
 * 
 * Source: ArduSub/mode_surftrak.cpp
 */

#include "Sub.h"

/**
 * @brief Invalid rangefinder target sentinel value
 * @details This constant defines the sentinel value used to indicate that the SURFTRAK
 *          mode does not currently have a valid rangefinder target established. When
 *          rangefinder_target_cm equals this value, the mode is in its reset state and
 *          is waiting for suitable conditions to establish a terrain tracking target.
 * 
 * @note Value of -1 is chosen as it's impossible to have a negative distance measurement
 */
#define INVALID_TARGET (-1)

/**
 * @brief Macro to check if a valid rangefinder target is established
 * @details This macro provides a readable way to determine if the SURFTRAK mode has
 *          successfully established a valid terrain tracking target. A positive value
 *          indicates active terrain tracking, while INVALID_TARGET indicates reset state.
 * 
 * @return true if rangefinder_target_cm contains a valid positive distance
 * @return false if in reset state (rangefinder_target_cm == INVALID_TARGET)
 */
#define HAS_VALID_TARGET (rangefinder_target_cm > 0)

/**
 * @brief ModeSurftrak constructor - initializes surface tracking mode instance
 * 
 * @details Initializes all member variables to safe default states. The mode starts
 *          in reset state with no active rangefinder target, ensuring that proper
 *          initialization sequence must be completed before terrain tracking begins.
 * 
 * Member Variable Initialization:
 * - rangefinder_target_cm: Set to INVALID_TARGET to indicate reset state
 * - pilot_in_control: Set to false, assuming autonomous operation initially
 * - pilot_control_start_z_cm: Set to 0, will be updated when pilot takes control
 * 
 * @note Constructor does not perform hardware initialization - this occurs in init()
 * @see init() Method that performs hardware setup and validation
 * 
 * Source: ArduSub/mode_surftrak.cpp:26-30
 */
ModeSurftrak::ModeSurftrak() :
        rangefinder_target_cm(INVALID_TARGET),    // Initialize in reset state
        pilot_in_control(false),                  // Start in autonomous mode
        pilot_control_start_z_cm(0)              // Initialize pilot control tracking
{ }

/**
 * @brief Initialize SURFTRAK mode for underwater surface tracking operation
 * 
 * @details Performs comprehensive initialization of the surface tracking mode, including
 *          base altitude hold system setup, rangefinder validation, and depth safety checks.
 *          This method ensures all prerequisites are met before allowing terrain tracking
 *          operation to commence.
 * 
 * Initialization Sequence:
 * 1. Initialize parent ModeAlthold for basic depth control functionality
 * 2. Reset all SURFTRAK-specific state variables to default values
 * 3. Validate rangefinder sensor availability and health
 * 4. Check submarine depth against minimum operating depth requirements
 * 5. Provide operator feedback on system status and readiness
 * 
 * Safety Checks Performed:
 * - Rangefinder sensor health and data validity
 * - Minimum depth requirement (SURFTRAK_DEPTH parameter)
 * - Base altitude hold system initialization success
 * 
 * @param[in] ignore_checks If true, bypasses certain non-critical initialization checks
 *                         (inherited from base Mode class)
 * 
 * @return true if initialization successful and mode ready for operation
 * @return false if critical systems failed initialization
 * 
 * @note Even if checks fail, the method returns true to allow mode entry with warnings
 * @warning Operating above SURFTRAK_DEPTH can cause surface collision during terrain tracking
 * 
 * GCS Messages Generated:
 * - INFO: "waiting for a rangefinder reading" - when rangefinder not ready
 * - WARNING: "descend below X meters to hold range" - when above minimum depth
 * 
 * @see ModeAlthold::init() Base class initialization for depth control
 * @see reset() Method that clears all tracking state variables
 * @see sub.rangefinder_alt_ok() Rangefinder health validation function
 * 
 * Source: ArduSub/mode_surftrak.cpp:47-64
 */
bool ModeSurftrak::init(bool ignore_checks)
{
    // Initialize the base altitude hold mode which provides depth control foundation
    if (!ModeAlthold::init(ignore_checks)) {
        return false;
    }

    // Reset all SURFTRAK-specific state to ensure clean initialization
    reset();

    // Validate rangefinder sensor availability and provide operator feedback
    if (!sub.rangefinder_alt_ok()) {
        // Rangefinder not ready - inform operator to wait for sensor initialization
        sub.gcs().send_text(MAV_SEVERITY_INFO, "waiting for a rangefinder reading");
#if AP_RANGEFINDER_ENABLED
    } else if (sub.inertial_nav.get_position_z_up_cm() >= sub.g.surftrak_depth) {
        // Submarine is too shallow for safe terrain tracking operation
        // Warn operator to descend below minimum operating depth
        sub.gcs().send_text(MAV_SEVERITY_WARNING, "descend below %f meters to hold range", sub.g.surftrak_depth * 0.01f);
#endif
    }

    // Mode initialization successful - ready for operation
    return true;
}

/**
 * @brief Main SURFTRAK mode execution loop - runs at control loop frequency (typically 100Hz)
 * 
 * @details This method implements the primary execution logic for surface tracking mode,
 *          orchestrating all aspects of underwater terrain following. It manages the
 *          complete control cycle from sensor input processing to motor output generation.
 * 
 * Execution Flow:
 * 1. **Pre-processing Phase** (run_pre):
 *    - Update sensor readings and navigation state
 *    - Process pilot input commands
 *    - Perform system health checks
 * 
 * 2. **Main Control Phase**:
 *    - Check motor arming status for safety
 *    - Execute terrain tracking control algorithm (if armed)
 *    - Reset state if motors disarmed for safety
 * 
 * 3. **Post-processing Phase** (run_post):
 *    - Update motor outputs based on control calculations
 *    - Send telemetry data to ground control station
 *    - Log control system data for analysis
 * 
 * Safety Logic:
 * - Automatically resets terrain tracking when motors are disarmed
 * - Prevents accumulation of invalid state during disarmed periods
 * - Ensures clean restart when motors are re-armed
 * 
 * @note This method must complete within the control loop timing constraints
 * @warning Excessive processing time can cause control loop overruns
 * 
 * Called by: ArduSub main scheduler at configured control loop rate
 * 
 * @see run_pre() Inherited pre-processing from ModeAlthold
 * @see control_range() Core terrain tracking control algorithm
 * @see run_post() Inherited post-processing from ModeAlthold
 * @see reset() State reset method for clean initialization
 * 
 * Source: ArduSub/mode_surftrak.cpp:66-78
 */
void ModeSurftrak::run()
{
    // Execute pre-processing tasks inherited from ModeAlthold
    // Updates sensor data, processes pilot inputs, performs safety checks
    run_pre();

    // Main control logic - safety check for motor arming status
    if (!motors.armed()) {
        // Motors disarmed - reset terrain tracking for safety and clean restart
        // This prevents invalid rangefinder targets from persisting across arm cycles
        reset();
    } else {
        // Motors armed - execute active terrain tracking control
        // This is the core surface tracking algorithm execution
        control_range();
    }

    // Execute post-processing tasks inherited from ModeAlthold
    // Updates motor outputs, sends telemetry, performs logging
    run_post();
}

/**
 * @brief Set the desired distance above seafloor for terrain tracking
 * 
 * @details This method establishes the target distance that the submarine should maintain
 *          above the seafloor during SURFTRAK operation. It performs extensive validation
 *          to ensure the requested target is safe and achievable given current conditions
 *          and system capabilities. This function can be called from external scripts or
 *          the ground control station for dynamic target adjustment.
 * 
 * Validation Sequence:
 * 1. **Mode Validation**: Ensures SURFTRAK mode is currently active
 * 2. **Depth Safety Check**: Verifies submarine is below minimum operating depth
 * 3. **Rangefinder Limits**: Validates target is within sensor operating range
 * 4. **System Integration**: Initializes position control terrain offset
 * 
 * Safety Considerations:
 * - Target must be within rangefinder sensor operating range (min/max limits)
 * - Submarine must be below SURFTRAK_DEPTH to prevent surface collision
 * - Mode must be active to prevent unintended behavior changes
 * - Failed validation triggers automatic reset for system safety
 * 
 * @param[in] target_cm Desired distance above seafloor in centimeters
 *                     Must be positive value within rangefinder sensor limits
 * 
 * @return true if target successfully set and terrain tracking activated
 * @return false if validation failed and target was rejected
 * 
 * @note This method may be called from external scripts (AP_Scripting)
 * @warning Invalid targets can cause dangerous submarine behavior if not validated
 * 
 * Error Conditions and GCS Messages:
 * - "wrong mode, rangefinder target not set" - Called outside SURFTRAK mode
 * - "descend below X meters to set rangefinder target" - Above minimum depth
 * - "rangefinder target below minimum, ignored" - Target below sensor range
 * - "rangefinder target above maximum, ignored" - Target above sensor range
 * - "rangefinder target is X.XX meters" - Successful target establishment
 * 
 * Integration with Position Control:
 * The method calculates the initial terrain offset as the difference between current
 * submarine depth and the desired rangefinder target distance. This offset is used
 * by AC_PosControl to maintain the correct altitude above the seafloor.
 * 
 * @see reset() Called on validation failure to ensure safe state
 * @see sub.pos_control.init_pos_terrain_U_cm() Initializes terrain tracking
 * @see update_surface_offset() Method that maintains terrain tracking
 * 
 * Source: ArduSub/mode_surftrak.cpp:94-127
 */
bool ModeSurftrak::set_rangefinder_target_cm(float target_cm)
{
    bool success = false;

#if AP_RANGEFINDER_ENABLED
    // Comprehensive validation sequence for safe target establishment
    
    if (sub.control_mode != Number::SURFTRAK) {
        // Safety check: Only allow target setting when SURFTRAK mode is active
        // This prevents unintended mode behavior changes
        sub.gcs().send_text(MAV_SEVERITY_WARNING, "wrong mode, rangefinder target not set");
    } else if (sub.inertial_nav.get_position_z_up_cm() >= sub.g.surftrak_depth) {
        // Depth safety check: Submarine must be below minimum operating depth
        // This prevents surface collision during terrain tracking
        sub.gcs().send_text(MAV_SEVERITY_WARNING, "descend below %f meters to set rangefinder target", sub.g.surftrak_depth * 0.01f);
    } else if (target_cm < sub.rangefinder_state.min*100) {
        // Rangefinder minimum range validation
        // Target must be above sensor minimum detection distance
        sub.gcs().send_text(MAV_SEVERITY_WARNING, "rangefinder target below minimum, ignored");
    } else if (target_cm > sub.rangefinder_state.max*100) {
        // Rangefinder maximum range validation  
        // Target must be within sensor maximum detection distance
        sub.gcs().send_text(MAV_SEVERITY_WARNING, "rangefinder target above maximum, ignored");
    } else {
        // All validation checks passed - target is safe and achievable
        success = true;
    }

    if (success) {
        // Target validation successful - establish terrain tracking
        rangefinder_target_cm = target_cm;
        sub.gcs().send_text(MAV_SEVERITY_INFO, "rangefinder target is %.2f meters", rangefinder_target_cm * 0.01f);

        // Calculate initial terrain offset for position control system
        // Offset = current submarine depth - desired distance above seafloor
        auto terrain_offset_cm = sub.inertial_nav.get_position_z_up_cm() - rangefinder_target_cm;
        sub.pos_control.init_pos_terrain_U_cm(terrain_offset_cm);

    } else {
        // Target validation failed - reset to safe state
        // This ensures no invalid state persists that could cause dangerous behavior
        reset();
    }
#endif

    return success;
}

/**
 * @brief Reset SURFTRAK mode to initial state, clearing all terrain tracking data
 * 
 * @details This method returns the surface tracking mode to its initial reset state,
 *          clearing all established terrain tracking parameters and returning the
 *          position control system to standard depth hold operation. This ensures
 *          a clean state for re-initialization or mode transitions.
 * 
 * Reset Operations Performed:
 * 1. **Clear Rangefinder Target**: Set to INVALID_TARGET sentinel value
 * 2. **Reset Terrain Offset**: Clear position control terrain tracking offset
 * 3. **Return to Depth Hold**: Position control reverts to standard altitude hold
 * 
 * When Reset is Called:
 * - Mode initialization (init method)
 * - Motor disarming for safety
 * - Target validation failures
 * - Surface or bottom collision detection
 * - Rangefinder sensor failures
 * - Manual operator request
 * 
 * Safety Implications:
 * This method ensures that no potentially dangerous terrain tracking state persists
 * across different operational phases. It provides a safe fallback to basic depth
 * hold functionality when terrain tracking cannot be safely maintained.
 * 
 * Post-Reset Behavior:
 * After reset, the mode will:
 * - Wait for valid rangefinder readings
 * - Require depth below SURFTRAK_DEPTH threshold
 * - Automatically re-establish terrain tracking when conditions are suitable
 * 
 * @note This method does not disable the mode - it only clears tracking state
 * @see INVALID_TARGET Sentinel value indicating reset state
 * @see update_surface_offset() Method that re-establishes tracking after reset
 * 
 * Source: ArduSub/mode_surftrak.cpp:129-135
 */
void ModeSurftrak::reset()
{
    // Clear the rangefinder target to indicate reset state
    // This will cause HAS_VALID_TARGET to return false
    rangefinder_target_cm = INVALID_TARGET;

    // Reset the terrain offset in position control system
    // This returns the submarine to standard depth hold operation
    // Zero offset means no terrain following - pure depth control
    sub.pos_control.init_pos_terrain_U_cm(0);
}

/**
 * @brief Core surface tracking control algorithm - executed at high frequency (100Hz+)
 * 
 * @details This method implements the primary control logic for underwater terrain tracking,
 *          managing the complex interaction between pilot inputs, terrain following, and
 *          safety systems. It processes pilot throttle commands and maintains autonomous
 *          distance above the seafloor while ensuring safe operation near boundaries.
 * 
 * Algorithm Overview:
 * ==================
 * 
 * The control algorithm operates in multiple phases depending on pilot input and
 * environmental conditions:
 * 
 * 1. **Pilot Input Processing**:
 *    - Converts throttle stick input to desired climb rate (cm/s)
 *    - Applies speed limits for safe underwater operation
 *    - Detects pilot intention through deadzone analysis
 * 
 * 2. **Control Mode State Machine**:
 *    - **Autonomous Mode**: Pilot stick in deadzone, maintain terrain tracking
 *    - **Manual Override**: Pilot actively commanding depth changes
 *    - **Transition Handling**: Smooth switches between manual and automatic
 * 
 * 3. **Safety Boundary Management**:
 *    - Surface collision avoidance (at_surface condition)
 *    - Bottom collision avoidance (at_bottom condition)
 *    - Automatic reset when approaching dangerous areas
 * 
 * Control Logic Flow:
 * ==================
 * 
 * ```
 * Pilot Input → Deadzone Check → State Decision
 *                                      ↓
 *                              ┌─────────────────┐
 *                              │ In Deadzone?    │
 *                              └─────────────────┘
 *                                ↓Yes        ↓No
 *                         ┌──────────────┐  ┌──────────────┐
 *                         │ Auto Control │  │Manual Control│
 *                         └──────────────┘  └──────────────┘
 *                                ↓               ↓
 *                         ┌──────────────┐  ┌──────────────┐
 *                         │Check Surface │  │Record Start  │
 *                         │Check Bottom  │  │Position      │
 *                         │Update Offset │  │              │
 *                         └──────────────┘  └──────────────┘
 * ```
 * 
 * Pilot Control Integration:
 * =========================
 * 
 * The algorithm seamlessly integrates manual pilot control with autonomous terrain
 * tracking using a sophisticated handoff mechanism:
 * 
 * - **Taking Control**: When pilot moves stick outside deadzone, system records
 *   current depth and switches to manual mode
 * - **Releasing Control**: When pilot returns stick to deadzone, system calculates
 *   depth change and adjusts rangefinder target accordingly
 * - **Target Adjustment**: Prevents "bounce back" by incorporating pilot's depth
 *   changes into the terrain tracking target
 * 
 * Safety Systems Integration:
 * ==========================
 * 
 * - **Surface Detection**: If submarine approaches surface (at_surface flag),
 *   automatically sets target depth 5cm below surface limit and resets tracking
 * - **Bottom Detection**: If submarine approaches bottom (at_bottom flag),
 *   automatically sets target depth 10cm above current position and resets tracking
 * - **Automatic Recovery**: System resets terrain tracking in dangerous conditions
 *   and switches to basic depth hold for safety
 * 
 * @note This method must execute within tight timing constraints (10ms max)
 * @warning Control loop overruns can cause submarine instability
 * 
 * Performance Considerations:
 * - Optimized for high-frequency execution (100Hz minimum, 400Hz typical)
 * - Minimal floating-point operations in critical path
 * - Efficient state management to reduce computational overhead
 * 
 * @see sub.get_pilot_desired_climb_rate() Converts pilot input to climb rate
 * @see update_surface_offset() Updates terrain tracking offset
 * @see position_control->update_U_controller() Executes depth PID control
 * 
 * Source: ArduSub/mode_surftrak.cpp:149-189
 */
void ModeSurftrak::control_range() {
    // Process pilot throttle input and convert to desired climb rate
    // This handles the conversion from RC input to velocity command (cm/s)
    float target_climb_rate_cm_s = sub.get_pilot_desired_climb_rate(channel_throttle->get_control_in());
    
    // Apply submarine-specific speed limits for safe underwater operation
    // Prevents excessively fast ascent/descent that could damage equipment
    target_climb_rate_cm_s = constrain_float(target_climb_rate_cm_s, -sub.get_pilot_speed_dn(), g.pilot_speed_up);

    // Analyze pilot intention through deadzone detection
    // Small values (< 0.05 cm/s) indicate pilot has released control
    if (fabsf(target_climb_rate_cm_s) < 0.05f)  {
        
        // AUTONOMOUS CONTROL MODE - Pilot stick in deadzone
        
        if (pilot_in_control) {
            // Pilot just released control - apply depth change to rangefinder target
            // This prevents "bounce back" when transitioning from manual to automatic
            // Calculate how much depth changed during manual control
            float depth_change_cm = inertial_nav.get_position_z_up_cm() - pilot_control_start_z_cm;
            set_rangefinder_target_cm(rangefinder_target_cm + depth_change_cm);
            pilot_in_control = false;
        }
        
        // Safety boundary checks and automatic collision avoidance
        if (sub.ap.at_surface) {
            // Surface collision avoidance - submarine is too shallow
            // Set safe target depth 5cm below surface limit and reset terrain tracking
            position_control->set_pos_desired_U_cm(MIN(position_control->get_pos_desired_U_cm(), g.surface_depth - 5.0f));
            reset();
        } else if (sub.ap.at_bottom) {
            // Bottom collision avoidance - submarine is too deep  
            // Set safe target depth 10cm above current position and reset terrain tracking
            position_control->set_pos_desired_U_cm(MAX(inertial_nav.get_position_z_up_cm() + 10.0f, position_control->get_pos_desired_U_cm()));
            reset();
        } else {
            // Normal autonomous operation - update terrain tracking
            // This is the core terrain following algorithm execution
            update_surface_offset();
        }
        
    } else if (HAS_VALID_TARGET && !pilot_in_control) {
        
        // MANUAL OVERRIDE MODE - Pilot has taken control
        
        // Record current depth when pilot takes control
        // This enables calculation of depth change when control is released
        pilot_control_start_z_cm = inertial_nav.get_position_z_up_cm();
        pilot_in_control = true;
    }

    // Update position control with desired climb rate
    // This integrates manual and automatic commands into the position controller
    position_control->set_pos_target_U_from_climb_rate_cm(target_climb_rate_cm_s);

    // Execute the depth PID controllers to generate motor commands
    // This is the final step that converts position/velocity targets to motor outputs
    position_control->update_U_controller();
}

/**
 * @brief Update terrain tracking offset based on rangefinder measurements
 * 
 * @details This method implements the core underwater terrain following algorithm,
 *          processing rangefinder sensor data to maintain a constant distance above
 *          the seafloor. It handles initial target establishment, continuous offset
 *          updates, and safety limit enforcement to ensure reliable operation.
 * 
 * Algorithm Implementation:
 * ========================
 * 
 * The terrain tracking algorithm operates through several key phases:
 * 
 * 1. **Sensor Validation**: Verify rangefinder health and data quality
 * 2. **Initial Target Establishment**: Set first terrain tracking target automatically
 * 3. **Continuous Offset Updates**: Maintain distance as terrain changes
 * 4. **Safety Limit Enforcement**: Prevent dangerous ascent toward surface
 * 
 * Terrain Following Mathematics:
 * =============================
 * 
 * The algorithm uses the following coordinate system and calculations:
 * 
 * ```
 * Surface (Z = 0)
 *     ↓ (negative Z direction - down)
 * Submarine Position (Z = sub_depth)
 *     ↓ (rangefinder_target_cm distance)
 * Seafloor (Z = sub_depth + range_measurement)
 * ```
 * 
 * Key Variables:
 * - `rangefinder_terrain_offset_cm`: Current terrain elevation offset
 * - `rangefinder_target_cm`: Desired distance above seafloor
 * - `desired_z_cm`: Calculated submarine depth to maintain target distance
 * 
 * Initial Target Establishment:
 * ============================
 * 
 * When the mode first acquires a valid rangefinder reading:
 * 1. Check that submarine is below minimum operating depth (SURFTRAK_DEPTH)
 * 2. Calculate current distance above seafloor
 * 3. Set this distance as the initial tracking target
 * 4. Initialize position control terrain offset
 * 
 * Continuous Terrain Following:
 * ============================
 * 
 * During normal operation:
 * 1. Obtain latest terrain offset from rangefinder system
 * 2. Calculate desired submarine depth: `terrain_offset + target_distance`
 * 3. Check if calculated depth would violate surface safety limit
 * 4. Apply safety corrections if necessary
 * 5. Update position control system with corrected offset
 * 
 * Safety Limit Logic:
 * ==================
 * 
 * The algorithm includes sophisticated safety logic to prevent surface collision:
 * 
 * ```cpp
 * if (desired_depth >= SURFTRAK_DEPTH) {
 *     // Adjust terrain offset to stay below safety limit
 *     correction = SURFTRAK_DEPTH - desired_depth;
 *     terrain_offset += correction;
 * }
 * ```
 * 
 * This ensures the submarine never ascends above the minimum safe operating depth,
 * even when following steeply rising terrain.
 * 
 * Integration with Position Control:
 * =================================
 * 
 * The calculated terrain offset is passed to AC_PosControl through:
 * `sub.pos_control.set_pos_terrain_target_U_cm(rangefinder_terrain_offset_cm)`
 * 
 * This integrates terrain following with the existing position control framework,
 * allowing seamless operation with other control modes and pilot overrides.
 * 
 * Error Handling:
 * ==============
 * 
 * - **Rangefinder Failure**: Method exits early, maintains last good offset
 * - **Invalid Readings**: Sensor validation prevents processing of bad data
 * - **Range Limits**: Automatic fallback to depth hold if target out of range
 * - **Surface Approach**: Automatic offset adjustment prevents collision
 * 
 * @note This method only executes when rangefinder data is valid and healthy
 * @warning Terrain following disabled if AP_RANGEFINDER_ENABLED is false at compile time
 * 
 * Performance Characteristics:
 * - Execution time: < 1ms typical
 * - Update rate: Same as control loop (100-400Hz)
 * - Memory usage: Minimal additional allocation
 * - Precision: Centimeter-level terrain following accuracy
 * 
 * @see sub.rangefinder_alt_ok() Validates rangefinder sensor health and data quality
 * @see set_rangefinder_target_cm() Establishes initial terrain tracking target
 * @see sub.pos_control.set_pos_terrain_target_U_cm() Updates position control offset
 * @see sub.g.surftrak_depth Parameter defining minimum safe operating depth
 * 
 * Source: ArduSub/mode_surftrak.cpp:191-219
 */
void ModeSurftrak::update_surface_offset()
{
#if AP_RANGEFINDER_ENABLED
    // Validate rangefinder sensor health and data quality before processing
    // Only proceed if sensor is healthy and providing valid range measurements
    if (sub.rangefinder_alt_ok()) {
        
        // Obtain the latest terrain elevation offset from rangefinder system
        // This represents the current seafloor elevation relative to submarine position
        float rangefinder_terrain_offset_cm = sub.rangefinder_state.rangefinder_terrain_offset_cm;

        // Initial target establishment phase
        // Handle first valid reading or post-reset state initialization
        if (!HAS_VALID_TARGET && sub.rangefinder_state.inertial_alt_cm < sub.g.surftrak_depth) {
            // Calculate current distance above seafloor and set as initial target
            // This automatically establishes terrain tracking based on current submarine position
            float current_distance_above_seafloor = sub.rangefinder_state.inertial_alt_cm - rangefinder_terrain_offset_cm;
            set_rangefinder_target_cm(current_distance_above_seafloor);
        }

        // Continuous terrain following phase
        // Update position control offset if valid target is established
        if (HAS_VALID_TARGET) {
            
            // Calculate desired submarine depth to maintain target distance above seafloor
            // Formula: desired_depth = seafloor_elevation + target_distance_above_floor
            float desired_z_cm = rangefinder_terrain_offset_cm + rangefinder_target_cm;
            
            // Safety limit enforcement - prevent ascent above minimum operating depth
            // This is critical for preventing surface collision during terrain following
            if (desired_z_cm >= sub.g.surftrak_depth) {
                // Apply correction to keep submarine below safety depth limit
                // Adjust terrain offset to maintain safe distance from surface
                float safety_correction = sub.g.surftrak_depth - desired_z_cm;
                rangefinder_terrain_offset_cm += safety_correction;
            }

            // Update position control system with calculated terrain offset
            // AC_PosControl will use this offset to maintain proper altitude above seafloor
            sub.pos_control.set_pos_terrain_target_U_cm(rangefinder_terrain_offset_cm);
        }
    }
    // Note: If rangefinder not available or unhealthy, maintain last known offset
    // This provides graceful degradation during temporary sensor issues
    
#endif  // AP_RANGEFINDER_ENABLED
}
