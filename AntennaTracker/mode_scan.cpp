/**
 * @file mode_scan.cpp
 * @brief Implementation of automatic antenna scanning mode for target acquisition
 *
 * @details This file implements the SCAN mode for the ArduPilot AntennaTracker,
 *          which provides automated antenna sweeping patterns when no valid target
 *          is available or when manually activated. The scanning mode systematically
 *          oscillates the antenna across configured yaw and pitch ranges to search
 *          for potential targets or maintain movement during signal loss.
 *
 * Source: AntennaTracker/mode_scan.cpp
 * 
 * The scanning algorithm implements:
 * - Bidirectional yaw sweeping between 0° and 360° with configurable speed
 * - Bidirectional pitch sweeping between PITCH_MIN and PITCH_MAX limits
 * - Safety interlocks preventing movement when manual control is active
 * - Automatic direction reversal at mechanical limits
 * - Smooth servo command generation through update_auto() integration
 *
 * @warning Scanning mode respects mechanical limits but operators must ensure
 *          antenna mounting allows full range movement without collision
 * @note Scanning speed is controlled by SCAN_SPEED_YAW and SCAN_SPEED_PITCH parameters
 * @note Manual control flags override scanning on a per-axis basis for safety
 */

#include "mode.h"

/**
 * @brief Main update method for antenna scanning mode
 * 
 * @details This method implements the primary execution loop for SCAN mode,
 *          delegating to the update_scan() algorithm in the base Mode class.
 *          Called at the main control loop rate (typically 50Hz) when SCAN
 *          mode is active.
 * 
 * The scanning mode provides several key safety and operational features:
 * - Automated target search patterns when vehicle telemetry is lost
 * - Configurable scanning speeds for different operational scenarios  
 * - Manual control override capability on individual axes
 * - Mechanical limit enforcement preventing hardware damage
 * - Smooth transitions between scanning and tracking modes
 *
 * @note This method is called at 50Hz rate during active scanning operations
 * @note Scanning patterns are defined by SCAN_SPEED_YAW and SCAN_SPEED_PITCH parameters
 * @note Manual control inputs on either axis will override scanning on that axis
 * 
 * @warning Ensure antenna mechanical limits are properly configured before enabling scan mode
 * @warning Verify adequate clearance exists for full-range antenna movement
 * 
 * Implementation Details:
 * - Delegates to Mode::update_scan() for core scanning algorithm
 * - Inherits safety checks and limit enforcement from base Mode class
 * - Integrates with servo control system through update_auto() calls
 * - Respects nav_status.manual_control_yaw and nav_status.manual_control_pitch flags
 * 
 * Source: AntennaTracker/mode.cpp:29-64 (update_scan implementation)
 * Source: AntennaTracker/mode.cpp:5-27 (update_auto servo command generation)
 */
void ModeScan::update()
{
    /**
     * Delegate to the core scanning algorithm implemented in the base Mode class.
     * 
     * The update_scan() method performs:
     * 1. Yaw axis scanning with automatic direction reversal at 0°/360° boundaries
     * 2. Pitch axis scanning with reversal at configured PITCH_MIN/PITCH_MAX limits  
     * 3. Manual control override checking on both axes
     * 4. Servo command generation via update_auto() integration
     * 5. Configurable scanning speeds via SCAN_SPEED_YAW/SCAN_SPEED_PITCH parameters
     * 
     * Scanning Pattern Algorithm:
     * - Yaw: Oscillates between 0° and 360° at configured speed
     * - Pitch: Oscillates between pitch_min and pitch_max limits
     * - Direction flags (scan_reverse_yaw/pitch) track current movement direction
     * - Speed controlled by scan_speed_yaw/pitch parameters (degrees/second)
     * - 0.02f time constant provides 50Hz update rate integration
     * 
     * Safety Systems:
     * - Manual control flags prevent automated movement when pilot override active
     * - Mechanical limit enforcement via constrain_float() operations
     * - Servo range validation before command generation
     * - Integration with main failsafe and emergency stop systems
     */
    update_scan();
}
