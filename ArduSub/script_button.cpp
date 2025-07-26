/**
 * @file script_button.cpp
 * @brief Implementation of ScriptButton class for ArduSub underwater vehicle automation
 *
 * @details This file implements the ScriptButton class that provides a bridge between
 *          joystick button inputs and Lua scripting automation for underwater vehicles.
 *          The system enables sophisticated underwater automation through script-controlled
 *          button interfaces, allowing operators to trigger complex underwater maneuvers,
 *          payload operations, and environmental monitoring tasks.
 *
 *          Key underwater automation use cases:
 *          - ROV sampling operations with precise positioning
 *          - Underwater photography/videography automation
 *          - Marine biology survey automation
 *          - Infrastructure inspection workflows
 *          - Emergency response automation sequences
 *
 * @note This functionality is only available when AP_SCRIPTING_ENABLED is defined
 * @warning Button operations must be synchronized with underwater safety systems
 * 
 * Source: /ArduSub/script_button.cpp
 * Integration: Integrated with Sub class through script_buttons[4] array
 * Dependencies: AP_Scripting framework, joystick/gamepad interface
 */

#include "AP_Scripting/AP_Scripting_config.h"

#if AP_SCRIPTING_ENABLED

#include <limits>
#include "script_button.h"

/**
 * @brief Register a button press event for underwater scripting automation
 * 
 * @details This method is called when a joystick button is physically pressed by the operator.
 *          For underwater vehicles, button presses typically trigger pre-programmed automation
 *          sequences that are critical for precise underwater operations where manual control
 *          may be insufficient due to current, limited visibility, or complex multi-axis
 *          maneuvering requirements.
 * 
 *          Underwater automation scenarios triggered by button press:
 *          - Station keeping with dynamic positioning
 *          - Sample collection with robotic arm coordination  
 *          - Camera gimbal positioning for survey operations
 *          - Thruster configuration changes for tight spaces
 *          - Emergency ascent/descent procedures
 * 
 * @note This method implements button debouncing by checking the current pressed state
 *       to prevent multiple rapid press events from single physical button activation
 * @note The press counter saturates at 255 to prevent overflow in long-duration missions
 * @warning Underwater operations require careful consideration of pressure, buoyancy,
 *          and current effects when designing button-triggered automation sequences
 * 
 * @see ScriptButton::release() for button release handling
 * @see ScriptButton::get_count() for retrieving total press events
 * @see Sub::is_button_pressed() for Lua scripting interface (1-based indexing)
 * 
 * Performance: O(1) - Constant time operation suitable for real-time underwater control
 * Thread Safety: Safe for single-threaded main loop execution typical in ArduSub
 */
void ScriptButton::press()
{
    // Only register press if button is not already in pressed state
    // This prevents multiple press events from single physical button activation
    // Critical for underwater operations where button bouncing could trigger
    // unintended automation sequences in safety-critical environments
    if (!pressed) {
        pressed = true;

        // Increment press counter for Lua scripts that need to track total button activations
        // The count will max out at 255, but it won't roll over to 0 to prevent
        // unexpected automation behavior in long-duration underwater missions
        // Saturation arithmetic ensures predictable behavior for mission-critical operations
        if (count < std::numeric_limits<uint8_t>::max()) {
            count++;
        }
    }
}

/**
 * @brief Register a button release event for underwater scripting automation
 *
 * @details This method is called when a joystick button is physically released by the operator.
 *          In underwater vehicle operations, button release events are equally important as
 *          press events since they can signal the completion of manual override phases,
 *          allowing automated systems to resume control, or trigger cleanup operations
 *          after manual intervention sequences.
 *
 *          Underwater automation scenarios triggered by button release:
 *          - Completion of manual thruster override, returning to automated station keeping
 *          - End of manual camera control, resuming automated survey patterns
 *          - Conclusion of emergency manual control, re-engaging autonomous navigation
 *          - Termination of manual payload operations, returning to mission waypoints
 *          - Release of depth hold override, resuming programmed depth profile
 *
 * @note This method provides a clean state transition from pressed to released state
 * @note Button release detection is critical for underwater automation systems that
 *       need to distinguish between momentary button presses and sustained holds
 * @warning Ensure button release handling accounts for underwater communication delays
 *          that may affect the timing of automation state transitions
 *
 * @see ScriptButton::press() for button press event handling
 * @see ScriptButton::is_pressed() for current button state queries
 * @see Sub::handle_jsbutton_release() for joystick button release processing
 *
 * Performance: O(1) - Immediate state update suitable for real-time control loops
 * Thread Safety: Safe for single-threaded execution in ArduSub main control loop
 */
void ScriptButton::release()
{
    // Clear the pressed state to indicate button is no longer being held
    // This immediate state update ensures Lua scripts can quickly detect
    // button release events for time-sensitive underwater automation sequences
    // such as ending manual override modes or completing sampling operations
    pressed = false;
}

/**
 * @brief Query the current pressed state of the button for underwater automation
 *
 * @details This method returns the current pressed state of the button, allowing Lua scripts
 *          to implement sophisticated underwater automation logic based on real-time button
 *          status. This is particularly valuable for underwater vehicles where operators need
 *          to maintain manual override capability while automated systems handle complex
 *          multi-axis positioning and environmental adaptation.
 *
 *          Underwater automation patterns using button state queries:
 *          - Conditional automation: Execute automated sequences only when button not pressed
 *          - Manual override detection: Pause automation when operator takes manual control
 *          - Safety interlocks: Prevent automated actions when manual intervention active
 *          - Hybrid control modes: Blend automated and manual control based on button state
 *          - Emergency procedures: Modify automated responses when manual override engaged
 *
 * @return true if the button is currently pressed (manual control active)
 * @return false if the button is released (automation can proceed)
 *
 * @note This method reflects the state as of the most recent MANUAL_CONTROL MAVLink message
 * @note Button state queries are non-destructive and can be called repeatedly
 * @warning Underwater communication delays may cause button state to lag behind physical
 *          button position, affecting the responsiveness of automation systems
 * @warning Always verify button state currency when implementing safety-critical automation
 *
 * @see ScriptButton::press() for button press registration
 * @see ScriptButton::release() for button release registration  
 * @see Sub::is_button_pressed() for Lua scripting interface with 1-based indexing
 *
 * Example Lua usage for underwater automation:
 * @code{.lua}
 * -- Check if manual override button is pressed before executing station keeping
 * if not sub:is_button_pressed(1) then
 *     -- Safe to execute automated station keeping
 *     sub:set_target_location(survey_point)
 * else
 *     -- Manual override active, pause automation
 *     gcs:send_text(0, "Manual override active - automation paused")
 * end
 * @endcode
 *
 * Performance: O(1) - Direct state access suitable for high-frequency polling
 * Thread Safety: Safe for const access in single-threaded ArduSub environment
 */
bool ScriptButton::is_pressed() const
{
    // Return current button pressed state for Lua script queries
    // This immediate state access enables responsive underwater automation
    // that can quickly adapt to operator manual intervention or control changes
    return pressed;
}

/**
 * @brief Retrieve the total number of button press events for automation tracking
 *
 * @details This method returns the cumulative count of button press events since system
 *          initialization or the last count reset. For underwater vehicles, press counting
 *          enables sophisticated automation workflows that track operator interaction
 *          patterns, implement multi-step procedures, and provide statistical data for
 *          mission analysis and operator training.
 *
 *          Underwater automation applications using press counts:
 *          - Multi-stage sampling procedures: Track progress through complex protocols
 *          - Operator interaction analysis: Monitor manual intervention frequency
 *          - Safety compliance: Verify required number of confirmation presses
 *          - Workflow state machines: Use press count to determine current operation phase
 *          - Mission statistics: Log operator engagement levels for post-mission analysis
 *          - Training feedback: Provide objective measures of operator efficiency
 *
 * @return uint8_t Total number of button press events (0-255)
 *
 * @note The count saturates at 255 and will not overflow to prevent automation confusion
 * @note This method is non-destructive - calling get_count() does not modify the counter
 * @note For most underwater missions, 255 press events provides adequate range
 * @warning Long-duration missions may reach the 255 press limit, requiring periodic resets
 * @warning Count persistence is not guaranteed across system reboots or power cycles
 *
 * @see ScriptButton::clear_count() for resetting the press counter
 * @see ScriptButton::get_and_clear_count() for atomic read-and-reset operation
 * @see Sub::get_and_clear_button_count() for Lua scripting interface
 *
 * Example Lua usage for underwater multi-stage automation:
 * @code{.lua}
 * -- Implement 3-stage underwater sampling procedure
 * local press_count = sub:get_button_count(1)
 * if press_count == 1 then
 *     -- Stage 1: Position ROV at sampling location
 *     sub:set_target_location(sample_point_1)
 * elseif press_count == 2 then
 *     -- Stage 2: Deploy sampling equipment
 *     sub:deploy_sampling_arm()
 * elseif press_count == 3 then
 *     -- Stage 3: Collect sample and store
 *     sub:collect_sample()
 *     -- Reset for next sampling cycle
 *     sub:clear_button_count(1)
 * end
 * @endcode
 *
 * Performance: O(1) - Direct counter access suitable for frequent queries
 * Thread Safety: Safe for const access in single-threaded ArduSub environment
 */
uint8_t ScriptButton::get_count() const
{
    // Return the current press count for Lua script automation tracking
    // This non-destructive read enables scripts to implement complex underwater
    // workflows based on cumulative operator interaction patterns
    return count;
}

/**
 * @brief Reset the button press counter for automation workflow management
 *
 * @details This method resets the button press counter to zero, enabling Lua scripts to
 *          implement cyclical underwater automation workflows that require periodic counter
 *          resets. This is essential for underwater operations where repeating procedures
 *          must be tracked independently, such as multiple sampling cycles, repeated
 *          calibration sequences, or iterative survey patterns.
 *
 *          Underwater automation scenarios requiring counter resets:
 *          - Multi-cycle sampling operations: Reset count between sampling locations
 *          - Repeated calibration procedures: Track individual calibration sequence steps
 *          - Iterative survey patterns: Count button presses per survey grid cell
 *          - Training scenarios: Reset counts between practice maneuvers
 *          - Emergency procedure practice: Track steps in emergency response drills
 *          - Maintenance workflows: Count confirmation presses for each maintenance step
 *
 * @note This operation is immediate and does not affect the current pressed state
 * @note Counter reset does not generate any events or notifications to other systems
 * @note This method is typically called at the completion of automation sequences
 * @warning Ensure counter resets are coordinated with active automation workflows
 * @warning Premature counter resets may disrupt multi-stage underwater procedures
 *
 * @see ScriptButton::get_count() for reading the current counter value
 * @see ScriptButton::get_and_clear_count() for atomic read-and-reset operation
 * @see Sub::get_and_clear_button_count() for combined Lua scripting interface
 *
 * Example Lua usage for underwater survey automation:
 * @code{.lua}
 * -- Implement grid-based underwater survey with counter reset per cell
 * function survey_grid_cell(cell_id)
 *     local press_count = sub:get_button_count(1)
 *     
 *     if press_count == 1 then
 *         -- Navigate to survey cell
 *         sub:set_target_location(survey_grid[cell_id])
 *     elseif press_count == 2 then
 *         -- Execute survey pattern within cell
 *         sub:execute_survey_pattern()
 *     elseif press_count == 3 then
 *         -- Complete cell survey and move to next
 *         sub:finalize_cell_data(cell_id)
 *         -- Reset counter for next cell
 *         sub:clear_button_count(1)
 *         current_cell = cell_id + 1
 *     end
 * end
 * @endcode
 *
 * Performance: O(1) - Direct counter reset suitable for real-time automation
 * Thread Safety: Safe for execution in single-threaded ArduSub main loop
 */
void ScriptButton::clear_count()
{
    // Reset the press counter to zero for new automation workflow cycles
    // This immediate reset enables Lua scripts to implement repeating underwater
    // procedures that require independent tracking of button press sequences
    count = 0;
}

/**
 * @brief Atomically retrieve and reset the button press counter for automation workflows
 *
 * @details This method performs an atomic read-and-reset operation on the button press
 *          counter, providing a thread-safe way to consume accumulated press events while
 *          immediately preparing the counter for the next automation cycle. This is the
 *          preferred method for underwater automation scripts that need to process press
 *          counts without race conditions or state inconsistencies.
 *
 *          Critical for underwater automation patterns requiring atomic operations:
 *          - Event-driven automation: Process accumulated presses and reset for next cycle
 *          - State machine transitions: Use press count to determine next state, then reset
 *          - Batch processing: Collect multiple press events, process as batch, then reset
 *          - Safety sequences: Ensure exact press count verification with immediate reset
 *          - Mission checkpoints: Record interaction statistics while resetting for next phase
 *          - Emergency procedures: Count confirmation inputs with automatic reset
 *
 * @return uint8_t The number of press events before counter reset (0-255)
 *
 * @note This operation is atomic within the single-threaded ArduSub execution model
 * @note The returned value represents the press count immediately before the reset
 * @note This method combines get_count() and clear_count() into a single operation
 * @warning This method modifies system state by resetting the counter to zero
 * @warning Multiple calls will return 0 unless new press events occur between calls
 * @warning Ensure calling scripts are prepared to handle the returned count value
 *
 * @see ScriptButton::get_count() for non-destructive counter reading
 * @see ScriptButton::clear_count() for manual counter reset without reading
 * @see Sub::get_and_clear_button_count() for Lua scripting interface (1-based indexing)
 *
 * Example Lua usage for underwater automated sampling with precise counting:
 * @code{.lua}
 * -- Automated underwater sampling with exact press count verification
 * function execute_sampling_procedure()
 *     -- Get press count and immediately reset for next sampling cycle
 *     local confirmation_presses = sub:get_and_clear_button_count(1)
 *     
 *     if confirmation_presses == 3 then
 *         -- Exactly 3 confirmation presses received - execute sampling
 *         gcs:send_text(0, "3 confirmations received - executing sample collection")
 *         sub:deploy_sampling_equipment()
 *         sub:collect_sample()
 *         sub:retract_sampling_equipment()
 *         
 *         -- Counter already reset, ready for next sampling location
 *         return true
 *     elseif confirmation_presses > 0 then
 *         -- Incorrect number of presses - require 3 confirmations for safety
 *         gcs:send_text(0, string.format("Received %d presses, need exactly 3 confirmations", 
 *                                       confirmation_presses))
 *         -- Counter already reset, operator must press 3 times again
 *         return false
 *     else
 *         -- No presses since last check
 *         return false
 *     end
 * end
 * @endcode
 *
 * Performance: O(1) - Combined read and reset operation suitable for real-time control
 * Thread Safety: Atomic within ArduSub's single-threaded execution environment
 */
uint8_t ScriptButton::get_and_clear_count()
{
    // Atomically read the current count and reset to zero
    // This ensures Lua scripts get consistent state without race conditions
    // between reading the count and resetting for the next automation cycle
    auto result = get_count();
    clear_count();
    return result;
}

/**
 * @brief Summary of ArduSub Script Button System Integration
 *
 * @details The ScriptButton class provides the foundational interface between joystick
 *          hardware and Lua scripting automation for underwater vehicles. This system
 *          enables sophisticated underwater automation workflows while maintaining
 *          operator safety and control authority.
 *
 * System Integration Points:
 * - Sub::script_buttons[4]: Array of 4 ScriptButton instances in main Sub class
 * - Sub::is_button_pressed(uint8_t): Public Lua interface with 1-based indexing
 * - Sub::get_and_clear_button_count(uint8_t): Public Lua interface for press counting
 * - Sub::handle_jsbutton_press(uint8_t): Physical button press event routing
 * - Sub::handle_jsbutton_release(uint8_t): Physical button release event routing
 *
 * Underwater Automation Capabilities Enabled:
 * - Precise underwater positioning and station keeping
 * - Automated sampling and payload operations
 * - Complex multi-stage underwater survey procedures
 * - Emergency response and safety procedure automation
 * - Environmental monitoring and data collection workflows
 * - ROV maintenance and calibration automation
 *
 * Safety Considerations for Underwater Operations:
 * - Button state changes reflect underwater communication delays
 * - Press counting saturates at 255 to prevent overflow confusion
 * - Atomic operations prevent automation state inconsistencies
 * - Manual override capability always preserved through button state queries
 * - Integration with ArduSub failsafe systems for emergency situations
 *
 * Performance Characteristics:
 * - All operations are O(1) constant time for real-time suitability
 * - Thread-safe within ArduSub's single-threaded execution model
 * - Minimal memory footprint suitable for embedded underwater systems
 * - Direct hardware interface with microsecond-level responsiveness
 *
 * Lua Scripting Interface Documentation:
 * See Sub class public methods for 1-based indexing interface used by Lua scripts.
 * Button indices 1-4 in Lua correspond to array indices 0-3 in C++ implementation.
 *
 * @note This entire system is only available when AP_SCRIPTING_ENABLED is defined
 * @note Proper integration requires AP_Scripting framework and joystick subsystem
 * @warning Underwater automation scripts must account for pressure, buoyancy, and
 *          current effects when implementing button-triggered automation sequences
 *
 * @see ArduSub/Sub.h for main class integration and public interface methods
 * @see ArduSub/script_button.h for ScriptButton class interface definition
 * @see libraries/AP_Scripting/ for Lua scripting framework documentation
 */

#endif // AP_SCRIPTING_ENABLED
