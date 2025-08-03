#pragma once

#if AP_SCRIPTING_ENABLED

#include <AP_Common/AP_Common.h>

/**
 * @file script_button.h
 * @brief ArduSub Lua scripting button interface for underwater automation
 *
 * @details This header defines the ScriptButton class which provides a standardized
 *          interface for submarine operations to interact with joystick/gamepad buttons
 *          through Lua scripts. The interface enables underwater automation tasks
 *          such as payload deployment, light control, camera operations, and custom
 *          mission behaviors triggered by pilot button inputs.
 *
 * @note This functionality requires AP_SCRIPTING_ENABLED to be compiled in the firmware
 * @warning Button state is updated based on MANUAL_CONTROL MAVLink messages at typical
 *          rates of 10-50Hz. Time-critical operations should account for input latency.
 */

/**
 * @brief Submarine joystick button interface for Lua scripting integration
 *
 * @details The ScriptButton class provides dual-mode access to joystick button states
 *          for underwater vehicle automation. It supports both real-time state checking
 *          and event counting patterns commonly used in submarine operations:
 *          
 *          1. State-based control: Continuous actions while button is held (thruster control,
 *             light dimming, camera zoom)
 *          2. Event-based control: Discrete actions on button press events (payload drop,
 *             mode changes, equipment toggle)
 *          
 *          The button state is updated from MANUAL_CONTROL MAVLink messages received
 *          from the ground control station or joystick interface. Button presses are
 *          counted atomically to prevent race conditions in multi-threaded script
 *          execution environments.
 *
 * @note Integration Points:
 *       - MAVLink MANUAL_CONTROL message processing (GCS_MAVLink)
 *       - Lua scripting engine (AP_Scripting)
 *       - Joystick input handling (Sub vehicle class)
 *       - Button mapping configuration (parameter system)
 *
 * @warning Thread Safety: This class is designed for single-threaded access from
 *          the main ArduPilot loop. Concurrent access from multiple Lua scripts
 *          may result in inconsistent button state readings.
 *
 * Usage Examples:
 * @code{.lua}
 * -- Example 1: State-based underwater light control
 * local light_button = ScriptButton()
 * 
 * function update_lights()
 *     if light_button:is_pressed() then
 *         -- Gradually increase light intensity while button held
 *         increase_light_intensity()
 *     else
 *         -- Maintain current light level
 *         maintain_light_level()
 *     end
 * end
 * 
 * -- Example 2: Event-based payload deployment
 * local deploy_button = ScriptButton()
 * 
 * function check_payload_deploy()
 *     local press_count = deploy_button:get_and_clear_count()
 *     if press_count > 0 then
 *         gcs:send_text(6, string.format("Deploying payload: %d presses", press_count))
 *         -- Deploy payload mechanism
 *         deploy_scientific_payload()
 *     end
 * end
 * 
 * -- Example 3: Multi-function button with press counting
 * local mode_button = ScriptButton()
 * 
 * function handle_mode_button()
 *     local presses = mode_button:get_and_clear_count()
 *     if presses == 1 then
 *         -- Single press: Toggle camera recording
 *         toggle_camera_recording()
 *     elseif presses == 2 then
 *         -- Double press: Change dive mode
 *         change_dive_mode()
 *     elseif presses >= 3 then
 *         -- Triple press: Emergency surface
 *         initiate_emergency_surface()
 *     end
 * end
 * @endcode
 */
class ScriptButton {
public:
    /**
     * @brief Initialize a new ScriptButton instance for underwater automation
     *
     * @details Creates a ScriptButton object with initial state set to not pressed
     *          and zero press count. This constructor is typically called once per
     *          button during script initialization phase. Each ScriptButton instance
     *          should correspond to a unique joystick button mapping defined in the
     *          vehicle's button configuration parameters.
     *
     * @note The button instance must be connected to the vehicle's button processing
     *       system through proper parameter configuration for MANUAL_CONTROL messages
     * @note Initial state: pressed=false, count=0
     *
     * Usage in underwater scripts:
     * @code{.lua}
     * local thruster_button = ScriptButton()  -- Create button for thruster control
     * local camera_button = ScriptButton()    -- Create button for camera operations
     * local lights_button = ScriptButton()    -- Create button for light control
     * @endcode
     */
    ScriptButton(): pressed(false), count(0) {}

    /**
     * @brief Register a button press event for submarine automation
     *
     * @details This method is called internally by the ArduSub button processing
     *          system when a MANUAL_CONTROL message indicates the associated button
     *          has been pressed. It atomically updates both the pressed state and
     *          increments the press counter for event-based processing.
     *          
     *          The press event is typically triggered at 10-50Hz based on the
     *          MANUAL_CONTROL message rate from the ground control station.
     *
     * @note This method is called by the vehicle's button processing subsystem,
     *       not directly by Lua scripts
     * @note Thread safety: Designed for single-threaded access from main loop
     * @warning Excessive button press rates may cause counter overflow after 255 presses
     *
     * Integration flow:
     * MANUAL_CONTROL MAVLink message → GCS_MAVLink handler → Sub button processing → press()
     */
    void press();

    /**
     * @brief Register a button release event for submarine automation
     *
     * @details This method is called internally by the ArduSub button processing
     *          system when a MANUAL_CONTROL message indicates the associated button
     *          has been released. It updates the pressed state to false while
     *          preserving the accumulated press count for event-based processing.
     *
     * @note This method is called by the vehicle's button processing subsystem,
     *       not directly by Lua scripts
     * @note The press count is not affected by release events, only press events
     * @note Thread safety: Designed for single-threaded access from main loop
     *
     * Integration flow:
     * MANUAL_CONTROL MAVLink message → GCS_MAVLink handler → Sub button processing → release()
     */
    void release();

    /**
     * @brief Check if the button is currently pressed for real-time submarine control
     *
     * @details Returns the current pressed state of the button based on the most
     *          recently received MANUAL_CONTROL message. This method is ideal for
     *          continuous control applications where the script needs to perform
     *          actions while the button remains pressed.
     *          
     *          Common underwater applications include:
     *          - Continuous thruster control while button held
     *          - Variable light intensity based on button hold duration  
     *          - Camera zoom control with button state
     *          - Manipulator arm positioning
     *
     * @return true if button is currently pressed, false if released
     * @retval true Button is currently being pressed by operator
     * @retval false Button is currently released or not configured
     *
     * @note The pressed state reflects the most recent MANUAL_CONTROL message,
     *       which may be up to 100ms old depending on message rate
     * @note This method does not modify the internal state or press count
     * @warning Result may be stale if MANUAL_CONTROL messages are not being received
     *
     * @code{.lua}
     * -- Example: Continuous underwater light control
     * function update_dive_lights()
     *     if light_button:is_pressed() then
     *         -- Increase light intensity while button held
     *         current_intensity = math.min(current_intensity + 5, 100)
     *         pwm:set_output_pwm(LIGHT_PIN, intensity_to_pwm(current_intensity))
     *     end
     * end
     * @endcode
     */
    bool is_pressed() const WARN_IF_UNUSED;

    /**
     * @brief Get the accumulated button press count for event-based submarine automation
     *
     * @details Returns the number of button press events that have occurred since
     *          the last call to clear_count() or get_and_clear_count(). This method
     *          is useful for implementing discrete event-based behaviors where the
     *          number of button presses determines the action to take.
     *          
     *          The count is preserved across multiple calls to this method, allowing
     *          different parts of the script to check the same press count value.
     *
     * @return Number of button presses since last count clear (0-255)
     * @retval 0 No button presses since last clear, or button not configured
     * @retval 1-255 Number of press events accumulated
     *
     * @note This method does not clear the count - use clear_count() or 
     *       get_and_clear_count() to reset
     * @note Maximum count is 255 due to uint8_t storage, overflow wraps to 0
     * @warning Count may overflow if button is pressed more than 255 times without clearing
     *
     * @code{.lua}
     * -- Example: Check press count without clearing for multiple consumers
     * function monitor_emergency_button()
     *     local presses = emergency_button:get_count()
     *     if presses >= 3 then
     *         gcs:send_text(6, "Emergency button pressed " .. presses .. " times")
     *         -- Don't clear count here, let emergency handler clear it
     *     end
     * end
     * @endcode
     */
    uint8_t get_count() const WARN_IF_UNUSED;

    /**
     * @brief Clear the accumulated button press count for submarine automation reset
     *
     * @details Resets the internal press count to zero without affecting the current
     *          pressed state. This method is useful when you want to acknowledge
     *          previous button presses and start counting fresh events, typically
     *          after processing a batch of press events.
     *
     * @note The current pressed state (is_pressed()) is not affected by this operation
     * @note This operation is not atomic with respect to new press events
     * @warning If called during rapid button pressing, some press events might be lost
     *
     * @code{.lua}
     * -- Example: Process and clear button presses separately
     * function handle_mode_selection()
     *     local presses = mode_button:get_count()
     *     if presses > 0 then
     *         process_mode_change(presses)
     *         mode_button:clear_count()  -- Reset for next sequence
     *     end
     * end
     * @endcode
     */
    void clear_count();

    /**
     * @brief Get and atomically clear button press count for submarine event processing
     *
     * @details Returns the current press count and immediately resets it to zero
     *          in a single operation. This is the preferred method for event-based
     *          button processing in submarine automation scripts, as it ensures
     *          no press events are double-counted or lost between reading and clearing.
     *          
     *          This atomic operation is essential for reliable event processing in
     *          underwater automation where button presses trigger critical actions
     *          like payload deployment, emergency procedures, or mode changes.
     *
     * @return Number of button presses since last clear, then resets count to 0
     * @retval 0 No button presses occurred since last call
     * @retval 1-255 Number of press events, count now reset to 0
     *
     * @note This is the recommended method for event-based button processing
     * @note The operation is atomic - no press events can be lost between get and clear
     * @note Maximum return value is 255 due to uint8_t storage
     * @warning Button presses occurring during this call may increment from 0 immediately
     *
     * @code{.lua}
     * -- Example: Reliable underwater payload deployment system
     * function check_payload_deployment()
     *     local presses = deploy_button:get_and_clear_count()
     *     if presses == 1 then
     *         deploy_sample_collector()
     *         gcs:send_text(6, "Sample collector deployed")
     *     elseif presses == 2 then
     *         deploy_emergency_weight()
     *         gcs:send_text(6, "Emergency weight released")
     *     elseif presses >= 3 then
     *         initiate_emergency_surface()
     *         gcs:send_text(6, "EMERGENCY SURFACE INITIATED")
     *     end
     * end
     * 
     * -- Example: Multi-function camera control
     * function handle_camera_button()
     *     local count = camera_button:get_and_clear_count()
     *     if count > 0 then
     *         if count == 1 then
     *             toggle_camera_recording()
     *         elseif count == 2 then
     *             take_still_photo()
     *         else
     *             cycle_camera_mode()
     *         end
     *     end
     * end
     * @endcode
     */
    uint8_t get_and_clear_count();

private:
    /**
     * @brief Current button pressed state from most recent MANUAL_CONTROL message
     *
     * @details Tracks whether the button is currently being pressed based on the
     *          latest MANUAL_CONTROL MAVLink message received from the ground control
     *          station. Updated by press() and release() methods called from the
     *          vehicle's button processing subsystem.
     *
     * @note Updated at MANUAL_CONTROL message rate (typically 10-50Hz)
     * @note Only modified by press() and release() methods
     */
    bool pressed;

    /**
     * @brief Accumulated count of button press events for event-based processing
     *
     * @details Maintains a running total of button press events since the last
     *          clear operation. Incremented by press() method and reset by
     *          clear_count() or get_and_clear_count() methods. Uses uint8_t
     *          storage limiting maximum count to 255 presses.
     *
     * @note Incremented only on press events, not affected by release events
     * @note Wraps to 0 after 255 presses (overflow behavior)
     * @warning May lose counts if overflow occurs - scripts should clear regularly
     */
    uint8_t count;
};

/**
 * @brief Integration Notes for ArduSub Script Button System
 *
 * @details The ScriptButton class integrates with several ArduSub subsystems:
 *
 * 1. **MANUAL_CONTROL Message Processing**: Button states are updated from
 *    MAVLink MANUAL_CONTROL messages in the GCS_MAVLink subsystem
 *
 * 2. **Button Parameter Configuration**: Button mappings are configured through
 *    the parameter system (BTN0_FUNCTION, BTN1_FUNCTION, etc.)
 *
 * 3. **Lua Scripting Engine**: Script buttons are exposed to Lua through the
 *    AP_Scripting bindings system
 *
 * 4. **Vehicle Button Processing**: The Sub vehicle class processes button
 *    states and calls press()/release() methods appropriately
 *
 * @note Performance Considerations:
 *       - Button state updates occur at MANUAL_CONTROL message rate (10-50Hz)
 *       - Script polling of button state should not exceed this rate
 *       - Press counting is limited to 255 events to prevent memory overflow
 *       - All operations are designed for single-threaded access
 *
 * @warning Safety Considerations:
 *          - Button-triggered actions should include appropriate safety checks
 *          - Critical operations should require multiple button presses
 *          - Emergency procedures should have independent failsafe mechanisms
 *          - Button state may be stale if communication is lost
 *
 * For implementation examples and integration patterns, see:
 * - ArduSub/scripting examples in Tools/autotest/
 * - AP_Scripting/examples/ directory
 * - ArduSub parameter documentation for button configuration
 */

#endif // AP_SCRIPTING_ENABLED
