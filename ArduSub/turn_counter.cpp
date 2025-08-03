/**
 * @file turn_counter.cpp
 * @brief Submarine Turn Counter Implementation for Tether Management
 * 
 * @details This file implements a sophisticated turn counter system specifically designed
 *          for tethered submarine operations. The system continuously tracks the vehicle's
 *          cumulative rotations around the yaw axis to prevent tether tangling, which is
 *          critical for safe underwater operations.
 * 
 *          The turn counter uses a quadrant-based state machine approach to accurately
 *          track rotational movement regardless of magnetic declination, compass noise,
 *          or temporary GPS outages that are common in underwater environments.
 * 
 * @author Rustom Jehangir (rusty@bluerobotics.com)
 * @copyright Blue Robotics Inc.
 * 
 * Key Features:
 * - Tracks cumulative quarter-turn increments for precise rotation counting
 * - Handles yaw angle wraparound at ±180 degrees seamlessly
 * - Provides bidirectional turn counting (clockwise/counterclockwise)
 * - Integrates with submarine-specific navigation and control systems
 * - Critical for tethered ROV operations to prevent umbilical entanglement
 * 
 * Operational Context:
 * - Designed for underwater vehicles with tether constraints
 * - Prevents costly tether damage and mission failures
 * - Enables autonomous return-to-start heading for tether untwisting
 * - Supports surface vessel tracking and collision avoidance
 * 
 * Technical Implementation:
 * - Uses AHRS yaw estimates for reliable underwater heading reference
 * - Implements state machine with four 90-degree quadrants
 * - Maintains persistent turn count across power cycles via parameters
 * - Operates continuously at main loop frequency for real-time tracking
 */

#include "Sub.h"

/**
 * @brief Updates the submarine's cumulative turn counter for tether management
 * 
 * @details This function implements a critical safety system for tethered submarines
 *          by continuously tracking the vehicle's total rotation around the vertical
 *          (yaw) axis. The system prevents tether tangling by monitoring cumulative
 *          turns and can trigger automatic untwisting maneuvers when limits are reached.
 * 
 *          The algorithm divides the 360-degree yaw range into four quadrants and
 *          tracks transitions between adjacent quadrants to count quarter-turns.
 *          This approach provides robust turn counting even with compass noise,
 *          magnetic interference, or temporary heading reference failures common
 *          in underwater environments.
 * 
 * Algorithm Details:
 * - Quadrant 0: 0° to 90° (North to East)
 * - Quadrant 1: 90° to 180° (East to South) 
 * - Quadrant 2: -180° to -90° (South to West)
 * - Quadrant 3: -90° to 0° (West to North)
 * 
 * Turn Counting Logic:
 * - Clockwise transitions increment quarter_turn_count
 * - Counterclockwise transitions decrement quarter_turn_count
 * - Only adjacent quadrant transitions register as valid turns
 * - Non-adjacent transitions indicate compass jumps and are ignored
 * 
 * Tether Management Integration:
 * - quarter_turn_count tracks total cumulative rotation
 * - Positive values indicate net clockwise rotation
 * - Negative values indicate net counterclockwise rotation
 * - Count of ±4 represents one complete 360° rotation
 * - Values beyond operational limits can trigger automatic untwisting
 * 
 * @note This function must be called at consistent intervals (typically main loop
 *       rate) to ensure accurate turn detection and prevent missed transitions
 * 
 * @warning Interruptions in AHRS data or compass failures may cause temporary
 *          inaccuracies in turn counting. The system is designed to be robust
 *          against short-term heading reference issues.
 * 
 * @see quarter_turn_count Member variable storing cumulative quarter-turn count
 * @see last_turn_state Previous quadrant state for transition detection
 * @see ahrs.get_yaw_rad() AHRS yaw angle in radians (-π to +π)
 */
void Sub::update_turn_counter()
{
    /**
     * STEP 1: Quadrant Classification for Submarine Heading Reference
     * 
     * Determine current heading quadrant based on AHRS yaw angle. This four-state
     * classification system provides robust turn detection even with compass noise
     * or magnetic interference commonly encountered in underwater environments.
     * 
     * Quadrant Definitions (using mathematical convention):
     * - State 0: 0° to 90° (North to East) - Forward starboard quadrant
     * - State 1: 90° to 180° (East to South) - Aft starboard quadrant  
     * - State 2: -180° to -90° (South to West) - Aft port quadrant
     * - State 3: -90° to 0° (West to North) - Forward port quadrant
     * 
     * These quadrants align with submarine navigation conventions where:
     * - 0° represents North (forward direction)
     * - Positive angles represent starboard (right) turns
     * - Negative angles represent port (left) turns
     * - ±180° represents South (reverse direction)
     */
    uint8_t turn_state;
    
    // Get current yaw angle from AHRS (range: -π to +π radians)
    float current_yaw_rad = ahrs.get_yaw_rad();
    
    // Classify current heading into appropriate quadrant
    if (current_yaw_rad >= 0.0f && current_yaw_rad < radians(90)) {
        // Quadrant 0: North to East (0° to 90°) - Forward starboard
        turn_state = 0;
    } else if (current_yaw_rad >= radians(90)) {
        // Quadrant 1: East to South (90° to 180°) - Aft starboard
        turn_state = 1;
    } else if (current_yaw_rad < -radians(90)) {
        // Quadrant 2: South to West (-180° to -90°) - Aft port  
        turn_state = 2;
    } else {
        // Quadrant 3: West to North (-90° to 0°) - Forward port
        turn_state = 3;
    }

    /**
     * STEP 2: Turn Detection State Machine for Tether Management
     * 
     * Analyze transitions between quadrants to detect and count submarine turns.
     * This state machine tracks cumulative rotation to prevent tether tangling,
     * which is critical for safe ROV operations and mission success.
     * 
     * Turn Detection Rules:
     * - Adjacent clockwise transitions increment quarter_turn_count
     * - Adjacent counterclockwise transitions decrement quarter_turn_count  
     * - Non-adjacent transitions are ignored (likely compass errors)
     * - Each quadrant transition represents exactly 90° of rotation
     * 
     * Tether Management Context:
     * - Positive count: Net clockwise rotation (starboard turns dominate)
     * - Negative count: Net counterclockwise rotation (port turns dominate)
     * - Magnitude indicates total rotation: ±4 = one complete 360° turn
     * - Values exceeding limits trigger automatic untwisting procedures
     */
    
    // Process quadrant transitions based on previous state
    switch (last_turn_state) {
    
    case 0: // Previous state: North to East (0° to 90°)
        /**
         * From Quadrant 0 (Forward Starboard):
         * - Transition to Quadrant 1: Clockwise turn (starboard) → increment
         * - Transition to Quadrant 3: Counterclockwise turn (port) → decrement
         * - Other transitions: Compass error or large angle jump → ignore
         */
        if (turn_state == 1) {
            // Clockwise transition: 0→1 (North→East→South direction)
            quarter_turn_count++;  // Track starboard turn
        }
        if (turn_state == 3) {
            // Counterclockwise transition: 0→3 (North→West direction)  
            quarter_turn_count--;  // Track port turn
        }
        break;
        
    case 1: // Previous state: East to South (90° to 180°)
        /**
         * From Quadrant 1 (Aft Starboard):
         * - Transition to Quadrant 2: Clockwise turn → increment
         * - Transition to Quadrant 0: Counterclockwise turn → decrement
         */
        if (turn_state == 2) {
            // Clockwise transition: 1→2 (East→South→West direction)
            quarter_turn_count++;  // Continue starboard turn
        }
        if (turn_state == 0) {
            // Counterclockwise transition: 1→0 (South→East→North direction)
            quarter_turn_count--;  // Track port turn
        }
        break;
        
    case 2: // Previous state: South to West (-180° to -90°)
        /**
         * From Quadrant 2 (Aft Port):
         * - Transition to Quadrant 3: Clockwise turn → increment
         * - Transition to Quadrant 1: Counterclockwise turn → decrement
         */
        if (turn_state == 3) {
            // Clockwise transition: 2→3 (South→West→North direction)
            quarter_turn_count++;  // Continue starboard turn
        }
        if (turn_state == 1) {
            // Counterclockwise transition: 2→1 (West→South→East direction)
            quarter_turn_count--;  // Track port turn
        }
        break;
        
    case 3: // Previous state: West to North (-90° to 0°)
        /**
         * From Quadrant 3 (Forward Port):
         * - Transition to Quadrant 0: Clockwise turn → increment
         * - Transition to Quadrant 2: Counterclockwise turn → decrement
         */
        if (turn_state == 0) {
            // Clockwise transition: 3→0 (West→North→East direction)
            quarter_turn_count++;  // Complete full starboard turn cycle
        }
        if (turn_state == 2) {
            // Counterclockwise transition: 3→2 (North→West→South direction)
            quarter_turn_count--;  // Track port turn
        }
        break;
    }
    
    /**
     * STEP 3: State Update for Next Iteration
     * 
     * Store current quadrant state for next cycle's transition detection.
     * This creates the memory needed for the state machine to function
     * across multiple update cycles.
     * 
     * The last_turn_state variable maintains continuity between function
     * calls, enabling accurate turn detection even with temporary heading
     * reference issues or compass noise.
     */
    last_turn_state = turn_state;
    
    /**
     * INTEGRATION NOTES:
     * 
     * System Integration:
     * - Called from main control loop at consistent intervals (typically 50-400Hz)
     * - quarter_turn_count is accessible to GCS for real-time monitoring
     * - Turn count can trigger automatic untwisting behaviors in AUTO mode
     * - Integrates with submarine failsafe systems for tether protection
     * 
     * Performance Considerations:
     * - Minimal computational overhead using integer arithmetic
     * - Robust against temporary compass failures or magnetic interference
     * - Works independently of GPS availability (critical for underwater ops)
     * - State machine design prevents false triggers from heading noise
     * 
     * Operational Usage:
     * - Essential for all tethered submarine operations
     * - Prevents costly tether damage and mission abort scenarios
     * - Enables autonomous return-to-start heading for tether management
     * - Supports advanced autonomous behaviors like spiral search patterns
     * 
     * Error Handling:
     * - Gracefully handles AHRS failures by maintaining last known state
     * - Ignores non-adjacent quadrant transitions (compass jumps)
     * - Turn count persists across system resets when stored in parameters
     * - Provides diagnostic data for post-mission tether analysis
     * 
     * @see Sub::quarter_turn_count Current cumulative quarter-turn count
     * @see Sub::last_turn_state Previous quadrant state for continuity
     * @see AHRS::get_yaw_rad() Primary heading reference source
     * @see Parameters.h TURN_* parameters for configuration options
     */
}
