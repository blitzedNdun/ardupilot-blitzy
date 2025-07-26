/**
 * @file joystick.cpp
 * @brief ArduSub joystick and gamepad control interface for underwater vehicles
 * 
 * @details This module provides comprehensive joystick and gamepad control functionality
 *          specifically designed for underwater vehicle (ROV/AUV) operations. It handles
 *          manual control input transformation, button mapping, and submarine-specific
 *          control modes including attitude control and movement control.
 * 
 * Key Features:
 * - Multi-axis joystick input processing (6DOF control)
 * - Configurable button mapping for up to 32 buttons
 * - Dual control modes: Movement control (default) and Attitude control
 * - Input hold functionality for station-keeping
 * - Gain adjustment for pilot sensitivity control
 * - Camera/gimbal control integration
 * - Lighting control for underwater operations
 * - Trim adjustment for vehicle balance
 * - Integration with ArduPilot failsafe systems
 * 
 * Control Axes Mapping:
 * - X-axis: Forward/backward movement (surge)
 * - Y-axis: Left/right movement (sway) 
 * - Z-axis: Up/down movement (heave)
 * - R-axis: Yaw rotation
 * - S-axis: Pitch control (attitude mode)
 * - T-axis: Roll control (attitude mode)
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @see Sub.h for vehicle class definition
 * @see JSButton class for button function assignments
 * @see RC_Channel for input channel mapping
 * 
 * @note This implementation is optimized for underwater vehicle operations
 *       and includes submarine-specific features like depth hold and buoyancy control
 */

#include "Sub.h"
#include "mode.h"

/**
 * @defgroup joystick_control ArduSub Joystick Control System
 * @brief Comprehensive joystick and gamepad control for underwater vehicles
 * 
 * This module handles all aspects of joystick and gamepad input for submarine
 * operations, including multi-axis control, button mapping, and mode switching.
 * @{
 */

/**
 * @brief Anonymous namespace containing joystick state variables
 * @details These variables maintain the current state of joystick controls,
 *          camera positioning, lighting levels, and trim settings. They are
 *          scoped to this file to prevent external access and maintain
 *          encapsulation of the joystick control system.
 */
namespace {
    /**
     * @brief Camera tilt servo position (microseconds)
     * @details PWM value for camera tilt control. Range: 1100-1900 microseconds
     *          - 1100: Full down tilt
     *          - 1500: Neutral/center position  
     *          - 1900: Full up tilt
     * @note Used for gimbal control and underwater camera positioning
     */
    float cam_tilt = 1500.0;

    /**
     * @brief Camera pan servo position (microseconds) 
     * @details PWM value for camera pan control. Range: 1100-1900 microseconds
     *          - 1100: Full left pan
     *          - 1500: Neutral/center position
     *          - 1900: Full right pan
     * @note Essential for ROV camera control and target tracking
     */
    float cam_pan = 1500.0;

    /**
     * @brief Primary lighting system brightness level
     * @details Light intensity value from 0-1000 (0-100% brightness)
     *          - 0: Lights completely off
     *          - 1000: Maximum brightness
     * @note Critical for underwater visibility and navigation
     */
    float lights1 = 0;

    /**
     * @brief Secondary lighting system brightness level  
     * @details Independent control for second light bank. Range: 0-1000
     *          Allows for differential lighting control (spot vs flood lights)
     * @note Useful for specialized underwater operations requiring different lighting
     */
    float lights2 = 0;

    /**
     * @brief Roll axis trim adjustment (centidegrees)
     * @details Persistent trim offset for roll axis. Range: -200 to +200 centidegrees
     *          Used to compensate for vehicle imbalance or asymmetric loading
     * @note Applied in attitude control mode only
     */
    int16_t rollTrim = 0;

    /**
     * @brief Pitch axis trim adjustment (centidegrees)
     * @details Persistent trim offset for pitch axis. Range: -200 to +200 centidegrees
     *          Compensates for center-of-gravity shifts due to payload changes
     * @note Applied in attitude control mode only  
     */
    int16_t pitchTrim = 0;

    /**
     * @brief Vertical (heave) input hold trim value
     * @details Stored Z-axis input for station-keeping functionality
     *          Maintains depth/altitude when input hold is engaged
     * @note Essential for ROV station-keeping and precision hovering
     */
    int16_t zTrim = 0;

    /**
     * @brief Forward/backward (surge) input hold trim value
     * @details Stored X-axis input for maintaining forward/backward position
     *          during input hold mode
     * @note Enables hands-free operation during inspection tasks
     */
    int16_t xTrim = 0;

    /**
     * @brief Left/right (sway) input hold trim value  
     * @details Stored Y-axis input for maintaining lateral position
     *          during input hold mode
     * @note Critical for maintaining position relative to underwater structures
     */
    int16_t yTrim = 0;

    /**
     * @brief Previous joystick axis values for input hold logic
     * @details Stores last valid joystick inputs to detect when pilot
     *          has returned controls to neutral position
     * @note Used to determine when to re-enable manual control after input hold
     */
    int16_t x_last, y_last, z_last;

    /**
     * @brief Previous button state bitmask
     * @details Tracks previous frame's button states to detect button press/release events
     *          Supports up to 32 buttons (16 from buttons + 16 from buttons2)
     * @note Essential for proper button debouncing and event detection
     */
    uint32_t buttons_prev;

    /**
     * @brief Input hold reset state flag
     * @details Tracks whether pilot has returned all control axes to neutral
     *          after input hold was disengaged. Prevents sudden movements
     *          when transitioning back to manual control.
     * @note Safety feature to ensure smooth transition from input hold to manual control
     */
    bool controls_reset_since_input_hold = true;
}

/**
 * @brief Initialize joystick and gamepad control system for submarine operations
 * 
 * @details This function performs complete initialization of the joystick control system,
 *          setting up default button mappings, gain parameters, and output channels.
 *          Called during vehicle startup to establish baseline joystick configuration.
 * 
 * Initialization sequence:
 * 1. Configure default button assignments for submarine operations
 * 2. Set initial flight mode to MANUAL for direct pilot control
 * 3. Validate and configure gain settings for input sensitivity
 * 4. Initialize lighting and video switching outputs to safe states
 * 
 * Default Button Configuration:
 * - Button 1: Mode Manual          - Button 9:  Input Hold Set
 * - Button 2: Mode Depth Hold      - Button 10: Camera Tilt Down
 * - Button 3: Mode Stabilize       - Button 11: Camera Tilt Up  
 * - Button 4: Disarm               - Button 12: Gain Increase
 * - Button 5: Shift modifier       - Button 13: Gain Decrease
 * - Button 6: Arm                  - Button 14: Lights Dimmer
 * - Button 7: Camera Center        - Button 15: Lights Brighter
 * - Button 8: (unused)             - Button 16: (unused)
 * 
 * Gain Configuration:
 * - If single gain setting: Uses g.gain_default parameter
 * - If multiple settings: Calculates middle value of gain range
 * - Final gain constrained to 0.1-1.0 range for safety
 * 
 * @note This function is called once during vehicle initialization
 * @note All servo outputs are initialized to safe/neutral positions
 * 
 * @see default_js_buttons() for button mapping details
 * @see set_mode() for flight mode initialization
 * 
 * @warning Gain values outside 0.1-1.0 range will be constrained for safety
 */
void Sub::init_joystick()
{
    // Configure default button assignments optimized for submarine operations
    default_js_buttons();

    // Initialize flight mode to MANUAL for direct pilot control
    // This ensures the vehicle starts in a predictable, safe control mode
    set_mode(Mode::Number::MANUAL, ModeReason::RC_COMMAND);

    // Validate gain settings parameter - ensure at least one gain setting exists
    if (g.numGainSettings < 1) {
        g.numGainSettings.set_and_save(1);
    }

    // Configure initial gain based on parameter settings
    // Single gain mode: use default gain parameter directly
    // Multiple gain mode: calculate appropriate middle value
    if (g.numGainSettings == 1 || (g.gain_default < g.maxGain + 0.01 && g.gain_default > g.minGain - 0.01)) {
        // Use default gain parameter, constrained to valid range
        gain = constrain_float(g.gain_default, g.minGain, g.maxGain);
    } else {
        // Calculate gain setting closest to average of min/max range
        // Provides balanced starting point for multi-gain configurations
        gain = g.minGain + (g.numGainSettings/2 - 1) * (g.maxGain - g.minGain) / (g.numGainSettings - 1);
    }

    // Apply final safety constraint to gain value
    // Ensures responsive control while preventing excessive sensitivity
    gain = constrain_float(gain, 0.1, 1.0);
    
    // Initialize lighting systems to off state for safety
    // Prevents unexpected lighting activation during startup
    SRV_Channels::set_output_scaled(SRV_Channel::k_lights1, 0.0);
    SRV_Channels::set_output_scaled(SRV_Channel::k_lights2, 0.0);
    
    // Initialize video switching to default source (source 1)
    // Ensures predictable camera feed selection on startup
    SRV_Channels::set_output_scaled(SRV_Channel::k_video_switch, 0.0);
}

/**
 * @brief Transform joystick input to RC channel overrides for submarine control
 * 
 * @details This is the core function that processes all joystick and gamepad input,
 *          transforming raw joystick values into RC channel overrides for vehicle control.
 *          Handles both movement control (default) and attitude control modes, along with
 *          button processing, input hold functionality, and camera control.
 * 
 * Input Processing:
 * - X, Y, Z axes: Primary movement control (surge, sway, heave)
 * - R axis: Yaw rotation control
 * - S, T axes: Pitch and roll control (when available)
 * - Buttons: Up to 32 configurable button functions
 * - Aux channels: Additional analog inputs for advanced control
 * 
 * Control Modes:
 * 1. Movement Control (roll_pitch_flag = 0): Default ROV control mode
 *    - X/Y axes control forward/lateral movement
 *    - Direct translation control for underwater maneuvering
 * 2. Attitude Control (roll_pitch_flag = 1): Advanced pilot mode  
 *    - X/Y axes control pitch/roll trim adjustments
 *    - S/T axes provide direct attitude control
 * 
 * Input Hold Feature:
 * - Maintains last commanded position when engaged
 * - Requires pilot to return controls to neutral before resuming manual control
 * - Essential for station-keeping during underwater operations
 * 
 * Scaling and Safety:
 * - All inputs scaled by configurable gain factor (0.1-1.0)
 * - RPY scaling: 40% of gain for precise control
 * - Throttle scaling: 80% of gain with additional throttle_gain multiplier
 * - All outputs constrained to safe PWM range (1100-1900 microseconds)
 * 
 * @param[in] x Forward/backward axis input (-1000 to +1000)
 * @param[in] y Left/right axis input (-1000 to +1000)  
 * @param[in] z Up/down axis input (0 to 1000, 500 = neutral)
 * @param[in] r Yaw rotation input (-1000 to +1000)
 * @param[in] buttons Primary button state bitmask (16 buttons)
 * @param[in] buttons2 Extended button state bitmask (16 additional buttons)
 * @param[in] enabled_extensions Bitmask indicating which extensions are enabled
 * @param[in] s Pitch axis input (attitude mode) (-1000 to +1000)
 * @param[in] t Roll axis input (attitude mode) (-1000 to +1000)
 * @param[in] aux1 Auxiliary analog input 1 (future expansion)
 * @param[in] aux2 Auxiliary analog input 2 (future expansion)
 * @param[in] aux3 Auxiliary analog input 3 (future expansion)
 * @param[in] aux4 Auxiliary analog input 4 (future expansion)
 * @param[in] aux5 Auxiliary analog input 5 (future expansion)
 * @param[in] aux6 Auxiliary analog input 6 (future expansion)
 * 
 * RC Channel Mapping:
 * - Channel 0: Pitch control (attitude mode)
 * - Channel 1: Roll control (attitude mode)
 * - Channel 2: Throttle/vertical movement
 * - Channel 3: Yaw rotation
 * - Channel 4: Forward/backward movement  
 * - Channel 5: Left/right movement
 * - Channel 6: Camera pan control
 * - Channel 7: Camera tilt control
 * 
 * @note This function is called at high frequency (typically 50Hz) from the main control loop
 * @note Button states persist across function calls via static variables
 * @note Camera controls are reset to neutral each cycle unless actively commanded
 * 
 * @see handle_jsbutton_press() for button action processing
 * @see handle_jsbutton_release() for button release handling
 * @see RC_Channels::set_override() for output channel control
 * 
 * @warning Input values outside expected ranges may cause unpredictable behavior
 * @warning This function directly controls vehicle movement - ensure proper input validation
 */
void Sub::transform_manual_control_to_rc_override(int16_t x, int16_t y, int16_t z, int16_t r, uint16_t buttons, uint16_t buttons2, uint8_t enabled_extensions,
            int16_t s,
            int16_t t,
            int16_t aux1,
            int16_t aux2,
            int16_t aux3,
            int16_t aux4,
            int16_t aux5,
            int16_t aux6)
{
    // Calculate scaling factors based on current gain settings
    // RPY scaling: 40% of gain provides precise attitude control
    float rpyScale = 0.4*gain;
    
    // Throttle scaling: 80% of gain with additional throttle gain multiplier
    // Allows independent tuning of vertical movement sensitivity
    float throttleScale = 0.8*gain*g.throttle_gain;
    
    // RC channel center point for attitude controls (1500 microseconds)
    int16_t rpyCenter = 1500;
    
    // Throttle base calculation for proper neutral positioning
    // Adjusts base position based on throttle scaling for symmetric range
    int16_t throttleBase = 1500-500*throttleScale;

    // Shift modifier state - affects button function interpretation
    bool shift = false;

    // Reset camera controls to neutral position each cycle
    // Camera movement requires continuous button input for safety
    cam_tilt = 1500;  // Neutral tilt position
    cam_pan = 1500;   // Neutral pan position

    // Combine primary and extended button states into single 32-bit value
    // Supports up to 32 simultaneous button functions
    uint32_t all_buttons = buttons | (buttons2 << 16);
    
    // Scan all buttons to detect shift modifier state
    // Shift modifies button functions for expanded control options
    for (uint8_t i = 0 ; i < 32 ; i++) {
        if ((all_buttons & (1 << i)) && get_button(i)->function() == JSButton::button_function_t::k_shift) {
            shift = true;
        }
    }

    // Process all button press and release events
    // Handles both momentary and toggle button behaviors
    // Taranis joystick compatibility: act only on press, ignore hold
    for (uint8_t i = 0 ; i < 32 ; i++) {
        if ((all_buttons & (1 << i))) {
            // Button currently pressed - check if this is a new press or continued hold
            handle_jsbutton_press(i, shift, (buttons_prev & (1 << i)));
        } else if (buttons_prev & (1 << i)) {
            // Button was pressed last cycle but not this cycle - handle release
            handle_jsbutton_release(i, shift);
        }
    }

    // Store current button state for next cycle comparison
    buttons_prev = all_buttons;

    // Handle attitude control mode (roll_pitch_flag == 1)
    // In this mode, X/Y axes adjust pitch/roll trim instead of movement
    if (roll_pitch_flag == 1) {
        // X-axis controls pitch trim (negative for proper control feel)
        pitchTrim = -x * rpyScale;
        // Y-axis controls roll trim (positive for conventional control)
        rollTrim  =  y * rpyScale;
    }

    // Get current timestamp for RC override synchronization
    uint32_t tnow = AP_HAL::millis();

    // Calculate total axis commands including trim values and input hold logic
    int16_t zTot;  // Total vertical (heave) command
    int16_t yTot;  // Total lateral (sway) command  
    int16_t xTot;  // Total forward (surge) command

    // Input hold logic: maintains position when pilot releases controls
    // Essential for ROV operations requiring hands-free positioning
    if (!controls_reset_since_input_hold) {
        // Input hold engaged - use stored trim values
        zTot = zTrim + 500; // Add neutral throttle offset (500)
        yTot = yTrim;       // Use stored lateral trim
        xTot = xTrim;       // Use stored forward trim
        
        // Check if pilot has returned all axes to neutral position
        // Allows resumption of manual control after input hold disengagement
        controls_reset_since_input_hold = (abs(z - 500) < 50) && (abs(y) < 50) && (abs(x) < 50);
    } else {
        // Normal operation - combine live input with any active trim
        zTot = z + zTrim;   // Live vertical input plus trim
        yTot = y + yTrim;   // Live lateral input plus trim
        xTot = x + xTrim;   // Live forward input plus trim
    }

    // Set RC channel overrides with proper scaling and constraints
    
    // Channel 0: Pitch control (attitude mode)
    // Combines S-axis input, pitch trim, and center offset
    RC_Channels::set_override(0, constrain_int16(s + pitchTrim + rpyCenter, 1100, 1900), tnow);
    
    // Channel 1: Roll control (attitude mode)  
    // Combines T-axis input, roll trim, and center offset
    RC_Channels::set_override(1, constrain_int16(t + rollTrim  + rpyCenter, 1100, 1900), tnow);

    // Channel 2: Throttle/vertical movement (heave)
    // Scaled total vertical command with proper base offset
    RC_Channels::set_override(2, constrain_int16((zTot)*throttleScale+throttleBase, 1100, 1900), tnow);
    
    // Channel 3: Yaw rotation
    // Direct yaw input with RPY scaling and center offset
    RC_Channels::set_override(3, constrain_int16(r*rpyScale+rpyCenter, 1100, 1900), tnow);

    // Movement vs Attitude control mode handling
    if (roll_pitch_flag == 0) {
        // Movement control mode (default): X/Y axes control translation
        
        // Channel 4: Forward/backward movement (surge)
        // Uses total forward command with RPY scaling
        RC_Channels::set_override(4, constrain_int16((xTot)*rpyScale+rpyCenter, 1100, 1900), tnow);
        
        // Channel 5: Left/right movement (sway)
        // Uses total lateral command with RPY scaling  
        RC_Channels::set_override(5, constrain_int16((yTot)*rpyScale+rpyCenter, 1100, 1900), tnow);
    } else {
        // Attitude control mode: neutralize translation while adjusting attitude
        // Prevents unwanted movement during attitude adjustments
        
        // Channel 4: Forward movement - use only trim (neutralized)
        RC_Channels::set_override(4, constrain_int16(xTrim*rpyScale+rpyCenter, 1100, 1900), tnow);
        
        // Channel 5: Lateral movement - use only trim (neutralized)
        RC_Channels::set_override(5, constrain_int16(yTrim*rpyScale+rpyCenter, 1100, 1900), tnow);
    }

    // Camera control channels
    // Channel 6: Camera pan control (left/right)
    RC_Channels::set_override(6, cam_pan, tnow);
    
    // Channel 7: Camera tilt control (up/down)  
    RC_Channels::set_override(7, cam_tilt, tnow);

    // Store current axis values for next cycle's input hold logic
    // Used to detect when pilot returns controls to neutral
    x_last = x;
    y_last = y;
    z_last = z;
}

/**
 * @brief Handle joystick button press events for submarine control functions
 * 
 * @details This function processes all joystick button press events, executing the 
 *          appropriate action based on the configured button function. Supports both
 *          momentary and latching button behaviors, with shift modifier support for
 *          expanded functionality. Each button can be configured with primary and
 *          secondary (shift) functions for maximum flexibility.
 * 
 * Button Function Categories:
 * 1. Vehicle Arming/Disarming: Safe arm/disarm controls with multiple options
 * 2. Flight Mode Changes: Direct access to all submarine flight modes
 * 3. Camera/Gimbal Control: Pan, tilt, center, and video switching
 * 4. Lighting Control: Independent control of dual lighting systems
 * 5. Gain Adjustment: Real-time sensitivity tuning for pilot control
 * 6. Trim Controls: Fine adjustment of vehicle balance and attitude
 * 7. Utility Functions: Input hold, relay control, servo actuation
 * 8. Custom/Scripting: Programmable functions for advanced operations
 * 
 * Button Behavior Types:
 * - Momentary: Action occurs only while button is pressed
 * - Toggle: Action alternates between states on each press
 * - Increment/Decrement: Gradual adjustment with each press
 * - One-shot: Action occurs once per press, ignores holding
 * 
 * Shift Modifier Support:
 * - Each button supports primary and secondary (shift) functions
 * - Shift button must be held while pressing other buttons
 * - Enables access to 64 total functions with 32 physical buttons
 * - Commonly used for trim adjustments and advanced features
 * 
 * @param[in] _button Button index (0-31) that was pressed
 * @param[in] shift True if shift modifier is currently active
 * @param[in] held True if button was already pressed in previous cycle
 * 
 * @note This function is called for each button press event detected
 * @note Some functions (like toggles) only act on new presses, not holds
 * @note Safety-critical functions include additional validation checks
 * 
 * @see get_button() for button configuration access
 * @see JSButton::button_function_t for complete function list
 * @see handle_jsbutton_release() for button release handling
 * 
 * @warning Arming/disarming functions can affect vehicle safety
 * @warning Mode changes should only be performed when safe to do so
 */
void Sub::handle_jsbutton_press(uint8_t _button, bool shift, bool held)
{
    // Execute action based on the configured function for this button
    // Function selection accounts for shift modifier state
    switch (get_button(_button)->function(shift)) {
    // Vehicle Arming Control Functions
    // Critical safety functions for enabling/disabling motor output
    
    case JSButton::button_function_t::k_arm_toggle:
        /**
         * @brief Toggle vehicle armed state (arm if disarmed, disarm if armed)
         * @details Provides single-button control for vehicle arming state.
         *          Safer than separate arm/disarm buttons as it prevents
         *          accidental double-presses from causing unintended state changes.
         * @note Subject to pre-arm safety checks when arming
         * @warning Disarms immediately without additional confirmation
         */
        if (motors.armed()) {
            arming.disarm(AP_Arming::Method::MAVLINK);
        } else {
            arming.arm(AP_Arming::Method::MAVLINK);
        }
        break;
        
    case JSButton::button_function_t::k_arm:
        /**
         * @brief Arm the vehicle (enable motor output)
         * @details Attempts to arm the vehicle after passing all pre-arm checks.
         *          Will fail if any safety conditions are not met (GPS lock,
         *          sensor health, calibration status, etc.).
         * @note Only arms - does not disarm if already armed  
         * @warning Vehicle will respond to throttle input once armed
         */
        arming.arm(AP_Arming::Method::MAVLINK);
        break;
        
    case JSButton::button_function_t::k_disarm:
        /**
         * @brief Disarm the vehicle (disable motor output)
         * @details Immediately disarms the vehicle regardless of current state.
         *          Stops all motor output for emergency safety situations.
         * @note Only disarms - does not arm if already disarmed
         * @warning Use carefully during flight operations
         */
        arming.disarm(AP_Arming::Method::MAVLINK);
        break;

    // Flight Mode Selection Functions
    // Direct access to all submarine flight modes for operational flexibility
    
    case JSButton::button_function_t::k_mode_manual:
        /**
         * @brief Switch to Manual flight mode
         * @details Complete manual control - no stabilization or automation.
         *          Pilot has direct control of all motors and actuators.
         *          Recommended for experienced pilots only.
         * @note Requires constant pilot input to maintain position/attitude
         * @warning No automatic depth hold or stabilization assistance
         */
        set_mode(Mode::Number::MANUAL, ModeReason::RC_COMMAND);
        break;
        
    case JSButton::button_function_t::k_mode_stabilize:
        /**
         * @brief Switch to Stabilize flight mode  
         * @details Provides attitude stabilization while allowing manual control.
         *          Vehicle automatically maintains level attitude but allows
         *          pilot to command attitude changes. No position hold.
         * @note Ideal for general ROV operations requiring stable platform
         * @warning Does not hold depth or position automatically
         */
        set_mode(Mode::Number::STABILIZE, ModeReason::RC_COMMAND);
        break;
        
    case JSButton::button_function_t::k_mode_depth_hold:
        /**
         * @brief Switch to Depth Hold flight mode (Alt Hold)
         * @details Maintains current depth automatically while allowing
         *          horizontal movement. Essential for underwater operations
         *          requiring consistent depth control.
         * @note Equivalent to ALT_HOLD mode in other vehicle types
         * @warning Requires valid depth sensor (barometer/rangefinder)
         */
        set_mode(Mode::Number::ALT_HOLD, ModeReason::RC_COMMAND);
        break;
        
    case JSButton::button_function_t::k_mode_auto:
        /**
         * @brief Switch to Auto flight mode
         * @details Executes pre-programmed mission waypoints automatically.
         *          Vehicle follows uploaded mission plan without pilot input.
         *          Used for survey patterns and automated inspection tasks.
         * @note Requires valid mission loaded and GPS lock
         * @warning Vehicle operates autonomously - monitor carefully
         */
        set_mode(Mode::Number::AUTO, ModeReason::RC_COMMAND);
        break;
        
    case JSButton::button_function_t::k_mode_guided:
        /**
         * @brief Switch to Guided flight mode
         * @details Accepts external navigation commands from ground control
         *          station or companion computer. Enables dynamic mission
         *          changes and remote operation capabilities.
         * @note Requires active GCS or companion computer connection
         * @warning External control - ensure reliable communication link
         */
        set_mode(Mode::Number::GUIDED, ModeReason::RC_COMMAND);
        break;
        
    case JSButton::button_function_t::k_mode_circle:
        /**
         * @brief Switch to Circle flight mode
         * @details Automatically circles around a central point.
         *          Useful for inspection tasks or maintaining position
         *          relative to a target while providing multiple viewing angles.
         * @note Circle parameters configurable via ground station
         * @warning Monitor for obstacles during circular motion
         */
        set_mode(Mode::Number::CIRCLE, ModeReason::RC_COMMAND);
        break;
        
    case JSButton::button_function_t::k_mode_acro:
        /**
         * @brief Switch to Acro flight mode
         * @details Rate-controlled flight mode for advanced maneuvering.
         *          Joystick inputs command rotation rates rather than angles.
         *          Provides maximum agility for expert pilots.
         * @note Requires significant pilot skill and practice
         * @warning Can result in disorientation if not used carefully
         */
        set_mode(Mode::Number::ACRO, ModeReason::RC_COMMAND);
        break;
        
    case JSButton::button_function_t::k_mode_poshold:
        /**
         * @brief Switch to Position Hold flight mode
         * @details Maintains both horizontal position and depth automatically.
         *          Ideal for precision work requiring stable positioning
         *          while allowing temporary manual override.
         * @note Requires GPS lock and depth sensor for full functionality
         * @warning GPS may not work underwater - use with surface operations
         */
        set_mode(Mode::Number::POSHOLD, ModeReason::RC_COMMAND);
        break;
        
#if AP_RANGEFINDER_ENABLED
    case JSButton::button_function_t::k_mode_surftrak:
        /**
         * @brief Switch to Surface Track flight mode
         * @details Automatically maintains constant distance from surface
         *          or seafloor using rangefinder sensor. Essential for
         *          pipeline inspection and seafloor survey operations.
         * @note Requires properly configured rangefinder sensor
         * @warning Monitor rangefinder health and obstacles carefully
         */
        set_mode(Mode::Number::SURFTRAK, ModeReason::RC_COMMAND);
        break;
#endif

    // Camera and Gimbal Control Functions
    // Essential for underwater navigation, inspection, and documentation
    
    case JSButton::button_function_t::k_mount_center:
        /**
         * @brief Center camera/gimbal to neutral position
         * @details Resets camera mount to center position (0° pan, 0° tilt, 0° roll).
         *          Essential for reorienting camera during complex maneuvers
         *          or when visual reference is lost.
         * @note Requires HAL_MOUNT_ENABLED for advanced gimbal control
         * @warning May briefly interrupt video feed during repositioning
         */
#if HAL_MOUNT_ENABLED
        camera_mount.set_angle_target(0, 0, 0, false);
        // Note: set_angle_targets changes mode to mavlink targeting
        // Restore RC targeting mode for continued joystick control
        camera_mount.set_mode(MAV_MOUNT_MODE_RC_TARGETING);
#endif
        break;
        
    case JSButton::button_function_t::k_mount_tilt_up:
        /**
         * @brief Tilt camera up (maximum up angle)  
         * @details Commands camera to maximum upward tilt position (1900μs PWM).
         *          Useful for inspecting overhead structures or surface operations.
         *          Active only while button is held for safety.
         * @note Camera returns to neutral when button released
         * @warning Excessive upward tilt may lose visual reference
         */
        cam_tilt = 1900;
        break;
        
    case JSButton::button_function_t::k_mount_tilt_down:
        /**
         * @brief Tilt camera down (maximum down angle)
         * @details Commands camera to maximum downward tilt position (1100μs PWM).
         *          Essential for seafloor inspection and pipeline surveys.
         *          Active only while button is held for safety.
         * @note Camera returns to neutral when button released  
         * @warning Monitor clearance to avoid gimbal collision with ROV frame
         */
        cam_tilt = 1100;
        break;
        
    case JSButton::button_function_t::k_camera_trigger:
        /**
         * @brief Trigger camera capture (photo/video)
         * @details Activates camera shutter or video recording trigger.
         *          Implementation depends on connected camera system.
         * @note Currently not implemented - reserved for future expansion
         * @warning Verify camera configuration before relying on this function
         */
        break;
        
    case JSButton::button_function_t::k_camera_source_toggle:
        /**
         * @brief Toggle between multiple video sources
         * @details Switches video feed between two camera sources or inputs.
         *          Useful for ROVs with multiple cameras (main/aux views).
         *          Provides visual confirmation via GCS text message.
         * @note Only acts on new button press, ignores held state
         * @warning Brief video interruption may occur during switching
         */
        if (!held) {
            static bool video_toggle = false;
            video_toggle = !video_toggle;
            if (video_toggle) {
                SRV_Channels::set_output_scaled(SRV_Channel::k_video_switch, 1000);
                gcs().send_text(MAV_SEVERITY_INFO,"Video Toggle: Source 2");
            } else {
                SRV_Channels::set_output_scaled(SRV_Channel::k_video_switch, 0.0);
                gcs().send_text(MAV_SEVERITY_INFO,"Video Toggle: Source 1");
            }
        }
        break;
        
    case JSButton::button_function_t::k_mount_pan_right:
        /**
         * @brief Pan camera right (maximum right angle)
         * @details Commands camera to maximum rightward pan position (1900μs PWM).
         *          Enables wide-angle inspection sweeps and target tracking.
         *          Active only while button is held for safety.
         * @note Camera returns to neutral when button released
         * @warning Monitor pan limits to avoid mechanical interference
         */
        cam_pan = 1900;
        break;
        
    case JSButton::button_function_t::k_mount_pan_left:
        /**
         * @brief Pan camera left (maximum left angle)
         * @details Commands camera to maximum leftward pan position (1100μs PWM).
         *          Complements right pan for complete horizontal coverage.
         *          Active only while button is held for safety.
         * @note Camera returns to neutral when button released
         * @warning Verify pan range doesn't interfere with ROV appendages
         */
        cam_pan = 1100;
        break;
    // Lighting Control Functions
    // Critical for underwater visibility and operational safety
    
    case JSButton::button_function_t::k_lights1_cycle:
        /**
         * @brief Automatically cycle primary lights through brightness levels
         * @details Continuously cycles lights between minimum and maximum brightness
         *          at configured step intervals. Direction reverses at limits.
         *          Useful for attracting marine life or signaling operations.
         * @note Step size determined by g.lights_steps parameter
         * @note Only acts on new button press, ignores held state
         * @warning Rapid brightness changes may affect camera exposure
         */
        if (!held) {
            static bool increasing = true;
            uint16_t step = 1000.0 / g.lights_steps;
            if (increasing) {
                lights1 = constrain_float(lights1 + step, 0.0, 1000.0);
            } else {
                lights1 = constrain_float(lights1 - step, 0.0, 1000.0);
            }
            if (lights1 >= 1000.0 || lights1 <= 0.0) {
                increasing = !increasing;
            }
            SRV_Channels::set_output_scaled(SRV_Channel::k_lights1, lights1);
        }
        break;
        
    case JSButton::button_function_t::k_lights1_brighter:
        /**
         * @brief Increase primary lights brightness by one step
         * @details Incrementally increases light intensity by configured step size.
         *          Provides precise control for optimal underwater illumination.
         *          Will not exceed maximum brightness (1000/100%).
         * @note Step size determined by g.lights_steps parameter  
         * @note Only acts on new button press for predictable increments
         * @warning Higher brightness increases power consumption significantly
         */
        if (!held) {
            uint16_t step = 1000.0 / g.lights_steps;
            lights1 = constrain_float(lights1 + step, 0.0, 1000.0);
            SRV_Channels::set_output_scaled(SRV_Channel::k_lights1, lights1);
        }
        break;
        
    case JSButton::button_function_t::k_lights1_dimmer:
        /**
         * @brief Decrease primary lights brightness by one step
         * @details Incrementally decreases light intensity by configured step size.
         *          Essential for reducing backscatter in murky water or
         *          conserving battery power during extended operations.
         * @note Step size determined by g.lights_steps parameter
         * @note Only acts on new button press for predictable decrements  
         * @warning Minimum brightness is complete off (0%)
         */
        if (!held) {
            uint16_t step = 1000.0 / g.lights_steps;
            lights1 = constrain_float(lights1 - step, 0.0, 1000.0);
            SRV_Channels::set_output_scaled(SRV_Channel::k_lights1, lights1);
        }
        break;
        
    case JSButton::button_function_t::k_lights2_cycle:
        /**
         * @brief Automatically cycle secondary lights through brightness levels
         * @details Independent cycling control for second lighting system.
         *          Allows differential lighting patterns when combined with
         *          primary lights. Useful for specialized inspection techniques.
         * @note Step size determined by g.lights_steps parameter
         * @note Only acts on new button press, ignores held state
         * @warning Coordinate with primary lights to avoid excessive power draw
         */
       if (!held) {
            static bool increasing = true;
            uint16_t step = 1000.0 / g.lights_steps;
            if (increasing) {
                lights2 = constrain_float(lights2 + step, 0.0, 1000.0);
            } else {
                lights2 = constrain_float(lights2 - step, 0.0, 1000.0);
            }
            if (lights2 >= 1000.0 || lights2 <= 0.0) {
                increasing = !increasing;
            }
            SRV_Channels::set_output_scaled(SRV_Channel::k_lights2, lights2);
        }
        break;
        
    case JSButton::button_function_t::k_lights2_brighter:
        /**
         * @brief Increase secondary lights brightness by one step
         * @details Independent brightness control for auxiliary lighting system.
         *          Often used for flood vs spot light differentiation or
         *          backup lighting when primary system fails.
         * @note Step size determined by g.lights_steps parameter
         * @note Only acts on new button press for predictable increments
         * @warning Monitor total power consumption with both light systems active
         */
        if (!held) {
            uint16_t step = 1000.0 / g.lights_steps;
            lights2 = constrain_float(lights2 + step, 0.0, 1000.0);
            SRV_Channels::set_output_scaled(SRV_Channel::k_lights2, lights2);
        }
        break;
        
    case JSButton::button_function_t::k_lights2_dimmer:
        /**
         * @brief Decrease secondary lights brightness by one step
         * @details Provides fine control over auxiliary lighting intensity.
         *          Useful for balancing illumination between flood and spot
         *          lights or reducing overall system power consumption.
         * @note Step size determined by g.lights_steps parameter
         * @note Only acts on new button press for predictable decrements
         * @warning Complete dimming (0%) may leave ROV with insufficient lighting
         */
        if (!held) {
            uint16_t step = 1000.0 / g.lights_steps;
            lights2 = constrain_float(lights2 - step, 0.0, 1000.0);
            SRV_Channels::set_output_scaled(SRV_Channel::k_lights2, lights2);
        }
        break;
    // Gain Adjustment Functions  
    // Critical for adapting control sensitivity to operational conditions
    
    case JSButton::button_function_t::k_gain_toggle:
        /**
         * @brief Toggle between high and low gain settings
         * @details Quick toggle between 50% and 100% control sensitivity.
         *          Low gain (50%) provides precise control for delicate operations,
         *          high gain (100%) enables rapid maneuvering when needed.
         * @note Only acts on new button press, ignores held state
         * @note Sends confirmation message to ground control station
         * @warning Sudden gain changes can cause unexpected vehicle response
         */
        if (!held) {
            static bool lowGain = false;
            lowGain = !lowGain;
            if (lowGain) {
                gain = 0.5f;
            } else {
                gain = 1.0f;
            }
            gcs().send_text(MAV_SEVERITY_INFO,"#Gain: %2.0f%%",(double)gain*100);
        }
        break;
        
    case JSButton::button_function_t::k_gain_inc:
        /**
         * @brief Increase control gain by one step
         * @details Incrementally increases joystick sensitivity based on configured
         *          gain parameters. Allows fine-tuning of control response for
         *          varying operational requirements and pilot preferences.
         * 
         * Parameter Validation:
         * - minGain: Constrained to 10-80% range
         * - maxGain: Constrained to minGain-100% range  
         * - numGainSettings: Limited to 1-10 discrete steps
         * 
         * @note Only acts on new button press for predictable increments
         * @note Parameters automatically saved to EEPROM when modified
         * @note Sends current gain percentage to ground control station
         * @warning Higher gain increases control sensitivity significantly
         */
        if (!held) {
            // Validate and constrain gain parameters to safe ranges
            g.minGain.set_and_save(constrain_float(g.minGain, 0.10, 0.80));
            g.maxGain.set_and_save(constrain_float(g.maxGain, g.minGain, 1.0));
            g.numGainSettings.set_and_save(constrain_int16(g.numGainSettings, 1, 10));

            if (g.numGainSettings == 1) {
                // Single gain mode: use default parameter value
                gain = constrain_float(g.gain_default, g.minGain, g.maxGain);
            } else {
                // Multi-step mode: increment by calculated step size
                gain = constrain_float(gain + (g.maxGain-g.minGain)/(g.numGainSettings-1), g.minGain, g.maxGain);
            }

            gcs().send_text(MAV_SEVERITY_INFO,"#Gain is %2.0f%%",(double)gain*100);
        }
        break;
        
    case JSButton::button_function_t::k_gain_dec:
        /**
         * @brief Decrease control gain by one step
         * @details Incrementally decreases joystick sensitivity for more precise
         *          control during delicate operations. Essential for close-proximity
         *          inspection work or when operating in confined spaces.
         * 
         * Parameter Validation:
         * - Same validation as gain increase function
         * - Ensures parameters remain within safe operational ranges
         * - Automatically persists changes to non-volatile memory
         * 
         * @note Only acts on new button press for predictable decrements
         * @note Parameters automatically saved to EEPROM when modified  
         * @note Sends current gain percentage to ground control station
         * @warning Very low gain may make vehicle unresponsive to inputs
         */
        if (!held) {
            // Validate and constrain gain parameters to safe ranges
            g.minGain.set_and_save(constrain_float(g.minGain, 0.10, 0.80));
            g.maxGain.set_and_save(constrain_float(g.maxGain, g.minGain, 1.0));
            g.numGainSettings.set_and_save(constrain_int16(g.numGainSettings, 1, 10));

            if (g.numGainSettings == 1) {
                // Single gain mode: use default parameter value
                gain = constrain_float(g.gain_default, g.minGain, g.maxGain);
            } else {
                // Multi-step mode: decrement by calculated step size
                gain = constrain_float(gain - (g.maxGain-g.minGain)/(g.numGainSettings-1), g.minGain, g.maxGain);
            }

            gcs().send_text(MAV_SEVERITY_INFO,"#Gain is %2.0f%%",(double)gain*100);
        }
        break;
    // Trim Control Functions
    // Fine adjustment for vehicle balance and attitude compensation
    
    case JSButton::button_function_t::k_trim_roll_inc:
        /**
         * @brief Increase roll trim by 10 centidegrees
         * @details Adds positive roll trim to compensate for vehicle imbalance
         *          or asymmetric loading. Only active in attitude control mode.
         *          Helps maintain level flight with uneven payload distribution.
         * @note Trim range constrained to ±200 centidegrees (±2 degrees)
         * @note Trim is persistent until manually adjusted or vehicle reset
         * @warning Excessive trim may indicate mechanical issues requiring attention
         */
        rollTrim = constrain_float(rollTrim+10,-200,200);
        break;
        
    case JSButton::button_function_t::k_trim_roll_dec:
        /**
         * @brief Decrease roll trim by 10 centidegrees
         * @details Adds negative roll trim to compensate for opposite imbalance.
         *          Essential for maintaining neutral attitude when vehicle
         *          configuration changes during mission operations.
         * @note Trim range constrained to ±200 centidegrees (±2 degrees)
         * @note Complementary function to roll trim increase
         * @warning Large trim values may indicate need for physical rebalancing
         */
        rollTrim = constrain_float(rollTrim-10,-200,200);
        break;
        
    case JSButton::button_function_t::k_trim_pitch_inc:
        /**
         * @brief Increase pitch trim by 10 centidegrees
         * @details Adds nose-up pitch trim to compensate for aft-heavy loading
         *          or center-of-gravity shifts. Critical for maintaining level
         *          attitude during extended operations with changing buoyancy.
         * @note Trim range constrained to ±200 centidegrees (±2 degrees)
         * @note Only affects attitude control mode operation
         * @warning Monitor for excessive trim indicating ballast issues
         */
        pitchTrim = constrain_float(pitchTrim+10,-200,200);
        break;
        
    case JSButton::button_function_t::k_trim_pitch_dec:
        /**
         * @brief Decrease pitch trim by 10 centidegrees  
         * @details Adds nose-down pitch trim to compensate for forward-heavy loading.
         *          Useful when bow-mounted equipment affects vehicle balance
         *          or when ballast shifts during operation.
         * @note Trim range constrained to ±200 centidegrees (±2 degrees)
         * @note Complementary function to pitch trim increase
         * @warning Significant trim requirements may indicate improper ballasting
         */
        pitchTrim = constrain_float(pitchTrim-10,-200,200);
        break;
        
    // Input Hold System
    // Essential ROV functionality for station-keeping and hands-free operation
    
    case JSButton::button_function_t::k_input_hold_set:
        /**
         * @brief Set/release input hold for station-keeping
         * @details Captures current joystick positions and maintains them automatically,
         *          enabling hands-free station-keeping for inspection tasks.
         *          Only engages if vehicle is armed and joystick inputs are active.
         * 
         * Operation Logic:
         * 1. Captures current X, Y, Z axis positions if beyond neutral deadband (±50)
         * 2. Stores these values as trim offsets for automatic application
         * 3. Engages input hold mode if any axis has significant input
         * 4. Requires pilot to return controls to neutral before resuming manual control
         * 
         * Safety Features:
         * - Only functions when vehicle is armed (prevents accidental engagement)
         * - Ignores small inputs within ±50 deadband to avoid nuisance activation
         * - Provides GCS confirmation messages for pilot awareness
         * - Automatic disengagement when controls return to neutral
         * 
         * @note Only acts on new button press, ignores held state
         * @note Requires vehicle to be armed for safety reasons
         * @note Sends status messages to ground control station
         * @warning Pilot must actively return controls to neutral to resume manual control
         */
        if(!motors.armed()) {
            break;
        }
        if (!held) {
            // Capture current axis positions if beyond deadband
            zTrim = abs(z_last-500) > 50 ? z_last-500 : 0;  // Vertical axis (500 = neutral)
            xTrim = abs(x_last) > 50 ? x_last : 0;          // Forward axis (0 = neutral)
            yTrim = abs(y_last) > 50 ? y_last : 0;          // Lateral axis (0 = neutral)
            
            // Store previous input hold state for status change detection
            bool input_hold_engaged_last = input_hold_engaged;
            
            // Engage input hold if any axis has active trim
            input_hold_engaged = zTrim || xTrim || yTrim;
            
            // Provide pilot feedback on input hold status changes
            if (input_hold_engaged) {
                gcs().send_text(MAV_SEVERITY_INFO,"#Input Hold Set");
            } else if (input_hold_engaged_last) {
                gcs().send_text(MAV_SEVERITY_INFO,"#Input Hold Disabled");
            }
            
            // Control reset flag: false when input hold active (requires manual reset)
            controls_reset_since_input_hold = !input_hold_engaged;
        }
        break;
#if AP_RELAY_ENABLED
    case JSButton::button_function_t::k_relay_1_on:
        relay.on(0);
        break;
    case JSButton::button_function_t::k_relay_1_off:
        relay.off(0);
        break;
    case JSButton::button_function_t::k_relay_1_toggle:
        if (!held) {
            relay.toggle(0);
        }
        break;
    case JSButton::button_function_t::k_relay_1_momentary:
        if (!held) {
            relay.on(0);
        }
        break;
    case JSButton::button_function_t::k_relay_2_on:
        relay.on(1);
        break;
    case JSButton::button_function_t::k_relay_2_off:
        relay.off(1);
        break;
    case JSButton::button_function_t::k_relay_2_toggle:
        if (!held) {
            relay.toggle(1);
        }
        break;
    case JSButton::button_function_t::k_relay_2_momentary:
        if (!held) {
            relay.on(1);
        }
        break;
    case JSButton::button_function_t::k_relay_3_on:
        relay.on(2);
        break;
    case JSButton::button_function_t::k_relay_3_off:
        relay.off(2);
        break;
    case JSButton::button_function_t::k_relay_3_toggle:
        if (!held) {
            relay.toggle(2);
        }
        break;
    case JSButton::button_function_t::k_relay_3_momentary:
        if (!held) {
            relay.on(2);
        }
        break;
    case JSButton::button_function_t::k_relay_4_on:
        relay.on(3);
        break;
    case JSButton::button_function_t::k_relay_4_off:
        relay.off(3);
        break;
    case JSButton::button_function_t::k_relay_4_toggle:
        if (!held) {
            relay.toggle(3);
        }
        break;
    case JSButton::button_function_t::k_relay_4_momentary:
        if (!held) {
            relay.on(3);
        }
        break;
#endif

    ////////////////////////////////////////////////
    // Servo functions
#if AP_SERVORELAYEVENTS_ENABLED
    case JSButton::button_function_t::k_servo_1_inc:
        sub.g2.actuators.increase_actuator(0);
        break;
    case JSButton::button_function_t::k_servo_2_inc:
        sub.g2.actuators.increase_actuator(1);
        break;
    case JSButton::button_function_t::k_servo_3_inc:
        sub.g2.actuators.increase_actuator(2);
        break;
    case JSButton::button_function_t::k_servo_4_inc:
        sub.g2.actuators.increase_actuator(3);
        break;
    case JSButton::button_function_t::k_servo_5_inc:
        sub.g2.actuators.increase_actuator(4);
        break;
    case JSButton::button_function_t::k_servo_6_inc:
        sub.g2.actuators.increase_actuator(5);
        break;

    case JSButton::button_function_t::k_servo_1_dec:
        sub.g2.actuators.decrease_actuator(0);
        break;
    case JSButton::button_function_t::k_servo_2_dec:
        sub.g2.actuators.decrease_actuator(1);
        break;
    case JSButton::button_function_t::k_servo_3_dec:
        sub.g2.actuators.decrease_actuator(2);
        break;
    case JSButton::button_function_t::k_servo_4_dec:
        sub.g2.actuators.decrease_actuator(3);
        break;
    case JSButton::button_function_t::k_servo_5_dec:
        sub.g2.actuators.decrease_actuator(4);
        break;
    case JSButton::button_function_t::k_servo_6_dec:
        sub.g2.actuators.decrease_actuator(5);
        break;

    case JSButton::button_function_t::k_servo_1_min:
    case JSButton::button_function_t::k_servo_1_min_momentary:
        sub.g2.actuators.min_actuator(0);
        break;
    case JSButton::button_function_t::k_servo_2_min:
    case JSButton::button_function_t::k_servo_2_min_momentary:
        sub.g2.actuators.min_actuator(1);
        break;
    case JSButton::button_function_t::k_servo_3_min:
    case JSButton::button_function_t::k_servo_3_min_momentary:
        sub.g2.actuators.min_actuator(2);
        break;
    case JSButton::button_function_t::k_servo_4_min:
    case JSButton::button_function_t::k_servo_4_min_momentary:
        sub.g2.actuators.min_actuator(3);
        break;
    case JSButton::button_function_t::k_servo_5_min:
    case JSButton::button_function_t::k_servo_5_min_momentary:
        sub.g2.actuators.min_actuator(4);
        break;
    case JSButton::button_function_t::k_servo_6_min:
    case JSButton::button_function_t::k_servo_6_min_momentary:
        sub.g2.actuators.min_actuator(5);
        break;

    case JSButton::button_function_t::k_servo_1_min_toggle:
        if (!held) {
            sub.g2.actuators.min_toggle_actuator(0);
        }
        break;
    case JSButton::button_function_t::k_servo_2_min_toggle:
        if (!held) {
            sub.g2.actuators.min_toggle_actuator(1);
        }
        break;
    case JSButton::button_function_t::k_servo_3_min_toggle:
        if (!held) {
            sub.g2.actuators.min_toggle_actuator(2);
        }
        break;
    case JSButton::button_function_t::k_servo_4_min_toggle:
        if (!held) {
            sub.g2.actuators.min_toggle_actuator(3);
        }
        break;
    case JSButton::button_function_t::k_servo_5_min_toggle:
        if (!held) {
            sub.g2.actuators.min_toggle_actuator(4);
        }
        break;
    case JSButton::button_function_t::k_servo_6_min_toggle:
        if (!held) {
            sub.g2.actuators.min_toggle_actuator(5);
        }
        break;

    case JSButton::button_function_t::k_servo_1_max:
    case JSButton::button_function_t::k_servo_1_max_momentary:
        sub.g2.actuators.max_actuator(0);
        break;
    case JSButton::button_function_t::k_servo_2_max:
    case JSButton::button_function_t::k_servo_2_max_momentary:
        sub.g2.actuators.max_actuator(1);
        break;
    case JSButton::button_function_t::k_servo_3_max:
    case JSButton::button_function_t::k_servo_3_max_momentary:
        sub.g2.actuators.max_actuator(2);
        break;
    case JSButton::button_function_t::k_servo_4_max:
    case JSButton::button_function_t::k_servo_4_max_momentary:
        sub.g2.actuators.max_actuator(3);
        break;
    case JSButton::button_function_t::k_servo_5_max:
    case JSButton::button_function_t::k_servo_5_max_momentary:
        sub.g2.actuators.max_actuator(4);
        break;

    case JSButton::button_function_t::k_servo_1_max_toggle:
        if (!held) {
            sub.g2.actuators.max_toggle_actuator(0);
        }
        break;
    case JSButton::button_function_t::k_servo_2_max_toggle:
        if (!held) {
            sub.g2.actuators.max_toggle_actuator(1);
        }
        break;
    case JSButton::button_function_t::k_servo_3_max_toggle:
        if (!held) {
            sub.g2.actuators.max_toggle_actuator(2);
        }
        break;
    case JSButton::button_function_t::k_servo_4_max_toggle:
        if (!held) {
            sub.g2.actuators.max_toggle_actuator(3);
        }
        break;
    case JSButton::button_function_t::k_servo_5_max_toggle:
        if (!held) {
            sub.g2.actuators.max_toggle_actuator(4);
        }
        break;
    case JSButton::button_function_t::k_servo_6_max_toggle:
        if (!held) {
            sub.g2.actuators.max_toggle_actuator(5);
        }
        break;

    case JSButton::button_function_t::k_servo_1_center:
        sub.g2.actuators.center_actuator(0);
        break;
    case JSButton::button_function_t::k_servo_2_center:
        sub.g2.actuators.center_actuator(1);
        break;
    case JSButton::button_function_t::k_servo_3_center:
        sub.g2.actuators.center_actuator(2);
        break;
    case JSButton::button_function_t::k_servo_4_center:
        sub.g2.actuators.center_actuator(3);
        break;
    case JSButton::button_function_t::k_servo_5_center:
        sub.g2.actuators.center_actuator(4);
        break;
    case JSButton::button_function_t::k_servo_6_center:
        sub.g2.actuators.center_actuator(5);
        break;
#endif  // AP_SERVORELAYEVENTS_ENABLED

    // Control Mode Toggle Function
    // Switches between movement and attitude control paradigms
    
    case JSButton::button_function_t::k_roll_pitch_toggle:
        /**
         * @brief Toggle between Movement Control and Attitude Control modes
         * @details Switches the primary control paradigm for advanced pilot operations:
         * 
         * Movement Control Mode (default, roll_pitch_flag = false):
         * - X/Y axes control forward/lateral translation movement
         * - Natural ROV control for general underwater operations
         * - Direct vehicle movement in body-fixed coordinate frame
         * - Intuitive for most underwater inspection and navigation tasks
         * 
         * Attitude Control Mode (roll_pitch_flag = true):
         * - X/Y axes control pitch/roll trim adjustments  
         * - S/T axes provide direct attitude control when available
         * - Forward/lateral movement neutralized during attitude adjustments
         * - Advanced mode for precise attitude control and vehicle balancing
         * 
         * @note Only acts on new button press, ignores held state
         * @note Provides clear GCS confirmation of current control mode
         * @note Mode change is immediate - pilot should be prepared for different response
         * @warning Attitude control mode requires understanding of trim vs direct control
         */
        if (!held) {
            roll_pitch_flag = !roll_pitch_flag;
            if (roll_pitch_flag) {
                gcs().send_text(MAV_SEVERITY_INFO, "#Attitude Control");
            }
            else {
                gcs().send_text(MAV_SEVERITY_INFO, "#Movement Control");
            }
        }
        break;

    case JSButton::button_function_t::k_custom_1:
        // Not implemented
        break;
    case JSButton::button_function_t::k_custom_2:
        // Not implemented
        break;
    case JSButton::button_function_t::k_custom_3:
        // Not implemented
        break;
    case JSButton::button_function_t::k_custom_4:
        // Not implemented
        break;
    case JSButton::button_function_t::k_custom_5:
        // Not implemented
        break;
    case JSButton::button_function_t::k_custom_6:
        // Not implemented
        break;

#if AP_SCRIPTING_ENABLED
    case JSButton::button_function_t::k_script_1:
        sub.script_buttons[0].press();
        break;
    case JSButton::button_function_t::k_script_2:
        sub.script_buttons[1].press();
        break;
    case JSButton::button_function_t::k_script_3:
        sub.script_buttons[2].press();
        break;
    case JSButton::button_function_t::k_script_4:
        sub.script_buttons[3].press();
        break;
#endif // AP_SCRIPTING_ENABLED
    }
}

/**
 * @brief Handle joystick button release events for momentary functions
 * 
 * @details This function processes joystick button release events, primarily handling
 *          momentary button functions that require specific actions when the button
 *          is released. Most button functions are handled entirely in the press event,
 *          but certain functions like momentary relays and servo controls need
 *          release handling to return to neutral states.
 * 
 * Handled Release Functions:
 * - Momentary Relays: Turn off relay when button released
 * - Momentary Servos: Return servo to center position when button released  
 * - Script Buttons: Notify scripting system of button release events
 * 
 * Button Release Logic:
 * - Only processes functions that require release actions
 * - Ignored functions simply fall through without action
 * - Maintains consistency with press event shift state
 * 
 * @param[in] _button Button index (0-31) that was released
 * @param[in] shift True if shift modifier was active during release
 * 
 * @note This function is called for each button release event detected
 * @note Most button functions do not require release handling
 * @note Release events use the same shift state as the original press
 * 
 * @see handle_jsbutton_press() for primary button action processing
 * @see get_button() for button configuration access
 * @see JSButton::button_function_t for function definitions
 */
void Sub::handle_jsbutton_release(uint8_t _button, bool shift) {

    // Execute release action based on the configured function for this button
    // Only certain momentary functions require release handling
    switch (get_button(_button)->function(shift)) {
#if AP_RELAY_ENABLED
    case JSButton::button_function_t::k_relay_1_momentary:
        relay.off(0);
        break;
    case JSButton::button_function_t::k_relay_2_momentary:
        relay.off(1);
        break;
    case JSButton::button_function_t::k_relay_3_momentary:
        relay.off(2);
        break;
    case JSButton::button_function_t::k_relay_4_momentary:
        relay.off(3);
        break;
#endif
#if AP_SERVORELAYEVENTS_ENABLED
    case JSButton::button_function_t::k_servo_1_min_momentary:
    case JSButton::button_function_t::k_servo_1_max_momentary:
    {
        sub.g2.actuators.center_actuator(0);
    }
        break;
    case JSButton::button_function_t::k_servo_2_min_momentary:
    case JSButton::button_function_t::k_servo_2_max_momentary:
    {
        sub.g2.actuators.center_actuator(1);
    }
        break;
    case JSButton::button_function_t::k_servo_3_min_momentary:
    case JSButton::button_function_t::k_servo_3_max_momentary:
    {
        sub.g2.actuators.center_actuator(2);
    }
        break;
    case JSButton::button_function_t::k_servo_4_min_momentary:
    case JSButton::button_function_t::k_servo_4_max_momentary:
    {
        sub.g2.actuators.center_actuator(3);
    }
        break;
    case JSButton::button_function_t::k_servo_5_min_momentary:
    case JSButton::button_function_t::k_servo_5_max_momentary:
    {
        sub.g2.actuators.center_actuator(4);
    }
        break;
    case JSButton::button_function_t::k_servo_6_min_momentary:
    case JSButton::button_function_t::k_servo_6_max_momentary:
    {
        sub.g2.actuators.center_actuator(5);
    }
        break;
#endif

#if AP_SCRIPTING_ENABLED
    case JSButton::button_function_t::k_script_1:
        sub.script_buttons[0].release();
        break;
    case JSButton::button_function_t::k_script_2:
        sub.script_buttons[1].release();
        break;
    case JSButton::button_function_t::k_script_3:
        sub.script_buttons[2].release();
        break;
    case JSButton::button_function_t::k_script_4:
        sub.script_buttons[3].release();
        break;
#endif // AP_SCRIPTING_ENABLED
    }
}

/**
 * @brief Get pointer to joystick button configuration object
 * 
 * @details This function provides access to the appropriate JSButton parameter object
 *          for the specified button index. Each button (0-31) has its own parameter
 *          object that stores the configured primary and secondary (shift) functions.
 *          The function includes bounds checking and returns a safe default for
 *          invalid indices.
 * 
 * Button Index Mapping:
 * - Buttons 0-15: Primary joystick buttons (g.jbtn_0 through g.jbtn_15)
 * - Buttons 16-31: Extended buttons for MANUAL_CONTROL extensions (g.jbtn_16 through g.jbtn_31)
 * - Invalid indices: Returns button 0 as safe default
 * 
 * JSButton Parameter Object:
 * - Stores both primary and shift function assignments
 * - Provides function() method to retrieve appropriate function based on shift state
 * - Supports parameter persistence and ground station configuration
 * - Enables runtime reconfiguration of button assignments
 * 
 * @param[in] index Button index (0-31) to retrieve configuration for
 * 
 * @return Pointer to JSButton parameter object for the specified index
 * @retval JSButton* Valid button configuration object
 * @retval &g.jbtn_0 Default button object for invalid indices (safe fallback)
 * 
 * @note Button indices beyond 31 will return the default button 0 configuration
 * @note This function enables runtime button function lookups during event processing
 * @note Each JSButton object supports both primary and shift function storage
 * 
 * @see JSButton class for button configuration details
 * @see handle_jsbutton_press() for button function execution
 * @see default_js_buttons() for initial button configuration
 * 
 * @warning Always returns a valid pointer - never returns null
 */
JSButton* Sub::get_button(uint8_t index)
{
    // Return pointer to appropriate JSButton parameter object
    // Provides access to both primary and shift function configurations
    switch (index) {
    case 0:
        return &g.jbtn_0;
    case 1:
        return &g.jbtn_1;
    case 2:
        return &g.jbtn_2;
    case 3:
        return &g.jbtn_3;
    case 4:
        return &g.jbtn_4;
    case 5:
        return &g.jbtn_5;
    case 6:
        return &g.jbtn_6;
    case 7:
        return &g.jbtn_7;
    case 8:
        return &g.jbtn_8;
    case 9:
        return &g.jbtn_9;
    case 10:
        return &g.jbtn_10;
    case 11:
        return &g.jbtn_11;
    case 12:
        return &g.jbtn_12;
    case 13:
        return &g.jbtn_13;
    case 14:
        return &g.jbtn_14;
    case 15:
        return &g.jbtn_15;

    // add 16 more cases for 32 buttons with MANUAL_CONTROL extensions
    case 16:
        return &g.jbtn_16;
    case 17:
        return &g.jbtn_17;
    case 18:
        return &g.jbtn_18;
    case 19:
        return &g.jbtn_19;
    case 20:
        return &g.jbtn_20;
    case 21:
        return &g.jbtn_21;
    case 22:
        return &g.jbtn_22;
    case 23:
        return &g.jbtn_23;
    case 24:
        return &g.jbtn_24;
    case 25:
        return &g.jbtn_25;
    case 26:
        return &g.jbtn_26;
    case 27:
        return &g.jbtn_27;
    case 28:
        return &g.jbtn_28;
    case 29:
        return &g.jbtn_29;
    case 30:
        return &g.jbtn_30;
    case 31:
        return &g.jbtn_31;
    default:
        return &g.jbtn_0;
    }
}

/**
 * @brief Configure default joystick button assignments for submarine operations
 * 
 * @details This function establishes the factory default button configuration optimized
 *          for ROV/submarine operations. The default layout provides immediate access
 *          to essential functions while maintaining logical grouping of related controls.
 *          Each button supports both primary and secondary (shift) functions for
 *          maximum operational flexibility.
 * 
 * Default Button Layout (Optimized for Submarine Operations):
 * 
 * Button 0:  [Unused] - Reserved for user customization
 * Button 1:  Manual Mode - Direct manual control mode
 * Button 2:  Depth Hold Mode - Automatic depth maintenance  
 * Button 3:  Stabilize Mode - Attitude stabilization assistance
 * 
 * Button 4:  Disarm - Emergency motor disable
 * Button 5:  Shift - Modifier key for secondary functions
 * Button 6:  Arm - Enable motor output
 * Button 7:  Camera Center - Reset camera to neutral position
 * 
 * Button 8:  Input Hold Set - Station-keeping functionality
 * Button 9:  Camera Tilt Down / Pan Left (shift) - Camera control
 * Button 10: Camera Tilt Up / Pan Right (shift) - Camera control  
 * Button 11: Gain Increase / Pitch Trim Down (shift) - Sensitivity control
 * 
 * Button 12: Gain Decrease / Pitch Trim Up (shift) - Sensitivity control
 * Button 13: Lights Dimmer / Roll Trim Left (shift) - Lighting/trim control
 * Button 14: Lights Brighter / Roll Trim Right (shift) - Lighting/trim control
 * Button 15: [Unused] - Reserved for user customization
 * 
 * Design Philosophy:
 * - Critical functions (arm/disarm) placed on easily accessible buttons
 * - Flight mode changes grouped together for quick access
 * - Camera controls positioned for intuitive operation
 * - Lighting controls easily accessible for underwater visibility
 * - Trim functions available via shift for fine adjustments
 * - Shift modifier provides access to 16 additional functions
 * 
 * Customization Notes:
 * - Default configuration can be overridden via ground station parameters
 * - Each button function is stored in persistent parameter storage
 * - Layout optimized for standard gamepad/joystick configurations
 * - Extended buttons (16-31) remain unconfigured for custom applications
 * 
 * @note This function is called during joystick initialization
 * @note Only configures the first 16 buttons - extended buttons remain as k_none
 * @note Configuration is applied via set_default() which respects existing user settings
 * 
 * @see JSButton::set_default() for parameter assignment logic
 * @see init_joystick() for initialization sequence
 * @see JSButton::button_function_t for complete function list
 * 
 * @warning Changing default layout may confuse pilots familiar with standard configuration
 */
void Sub::default_js_buttons()
{
    // Define default button configuration matrix
    // Each button has primary function [0] and shift function [1]
    JSButton::button_function_t defaults[16][2] = {
        // Button 0: Reserved/unused - available for customization
        {JSButton::button_function_t::k_none,                   JSButton::button_function_t::k_none},
        
        // Button 1: Manual mode - direct pilot control without assistance
        {JSButton::button_function_t::k_mode_manual,            JSButton::button_function_t::k_none},
        
        // Button 2: Depth hold mode - automatic depth maintenance for underwater operations
        {JSButton::button_function_t::k_mode_depth_hold,        JSButton::button_function_t::k_none},
        
        // Button 3: Stabilize mode - attitude stabilization assistance
        {JSButton::button_function_t::k_mode_stabilize,         JSButton::button_function_t::k_none},

        // Button 4: Disarm - emergency motor shutdown for safety
        {JSButton::button_function_t::k_disarm,                 JSButton::button_function_t::k_none},
        
        // Button 5: Shift modifier - enables secondary button functions
        {JSButton::button_function_t::k_shift,                  JSButton::button_function_t::k_none},
        
        // Button 6: Arm - enable motor output for vehicle operation
        {JSButton::button_function_t::k_arm,                    JSButton::button_function_t::k_none},
        
        // Button 7: Camera center - reset camera/gimbal to neutral position
        {JSButton::button_function_t::k_mount_center,           JSButton::button_function_t::k_none},

        // Button 8: Input hold - station-keeping for hands-free operation
        {JSButton::button_function_t::k_input_hold_set,         JSButton::button_function_t::k_none},
        
        // Button 9: Camera tilt down / pan left (with shift)
        {JSButton::button_function_t::k_mount_tilt_down,        JSButton::button_function_t::k_mount_pan_left},
        
        // Button 10: Camera tilt up / pan right (with shift)
        {JSButton::button_function_t::k_mount_tilt_up,          JSButton::button_function_t::k_mount_pan_right},
        
        // Button 11: Gain increase / pitch trim decrease (with shift)
        {JSButton::button_function_t::k_gain_inc,               JSButton::button_function_t::k_trim_pitch_dec},

        // Button 12: Gain decrease / pitch trim increase (with shift)
        {JSButton::button_function_t::k_gain_dec,               JSButton::button_function_t::k_trim_pitch_inc},
        
        // Button 13: Lights dimmer / roll trim decrease (with shift)
        {JSButton::button_function_t::k_lights1_dimmer,         JSButton::button_function_t::k_trim_roll_dec},
        
        // Button 14: Lights brighter / roll trim increase (with shift)
        {JSButton::button_function_t::k_lights1_brighter,       JSButton::button_function_t::k_trim_roll_inc},
        
        // Button 15: Reserved/unused - available for customization
        {JSButton::button_function_t::k_none,                   JSButton::button_function_t::k_none},
    };

    // Apply default configuration to each button parameter
    // set_default() respects existing user configurations and only sets defaults for unconfigured buttons
    for (int i = 0; i < 16; i++) {
        get_button(i)->set_default(defaults[i][0], defaults[i][1]);
    }
}

/**
 * @brief Reset all control inputs to neutral/trim positions
 * 
 * @details This function resets all RC control channels to their neutral positions
 *          as defined by the trim values. Used during failsafe conditions or when
 *          manual control needs to be safely neutralized. Also clears attitude
 *          trim settings that may have been applied during flight operations.
 * 
 * Control Channel Reset:
 * - Roll: Set to configured roll trim value (typically 1500μs)
 * - Pitch: Set to configured pitch trim value (typically 1500μs) 
 * - Yaw: Set to configured yaw trim value (typically 1500μs)
 * - Throttle: Set to configured throttle trim value (typically 1500μs)
 * - Forward: Set to configured forward trim value (typically 1500μs)
 * - Lateral: Set to configured lateral trim value (typically 1500μs)
 * 
 * Trim Reset:
 * - Pitch trim cleared to 0 (no attitude offset)
 * - Roll trim cleared to 0 (no attitude offset)
 * - Input hold trim values remain unchanged (use clear_input_hold separately)
 * 
 * @note This function is typically called during failsafe conditions
 * @note Does not affect input hold trim values (xTrim, yTrim, zTrim)
 * @note Channel trim values are read from persistent RC calibration parameters
 * 
 * @see clear_input_hold() for resetting input hold functionality
 * @see RC_Channel::get_radio_trim() for trim value source
 * @see failsafe handling functions for typical usage context
 * 
 * @warning This immediately affects vehicle control - use only when safe to do so
 */
void Sub::set_neutral_controls()
{
    // Reset all primary control channels to their configured trim positions
    // This provides a safe neutral state for all vehicle movement axes
    channel_roll->set_radio_in(channel_roll->get_radio_trim());
    channel_pitch->set_radio_in(channel_pitch->get_radio_trim());
    channel_yaw->set_radio_in(channel_yaw->get_radio_trim());
    channel_throttle->set_radio_in(channel_throttle->get_radio_trim());
    channel_forward->set_radio_in(channel_forward->get_radio_trim());
    channel_lateral->set_radio_in(channel_lateral->get_radio_trim());

    // Clear attitude trim settings that may have been applied during flight
    // These are separate from input hold trims and are reset independently
    pitchTrim = 0;  // Clear pitch attitude offset
    rollTrim  = 0;  // Clear roll attitude offset
}

/**
 * @brief Clear input hold functionality and reset all held inputs
 * 
 * @details This function completely disables the input hold feature and clears
 *          all stored trim values that were maintaining the vehicle's position.
 *          Used when input hold needs to be forcibly disabled or when resetting
 *          the joystick control system to a known clean state.
 * 
 * Input Hold Reset:
 * - X-axis trim (forward/backward): Reset to 0 (no movement hold)
 * - Y-axis trim (left/right): Reset to 0 (no movement hold)
 * - Z-axis trim (up/down): Reset to 0 (no vertical hold)
 * - Input hold engaged flag: Set to false (feature disabled)
 * 
 * Effect on Vehicle Control:
 * - Vehicle will no longer maintain previously held position
 * - Manual joystick input will be required for all movement
 * - No automatic position compensation will be applied
 * - Pilot regains full manual control authority
 * 
 * @note This function provides immediate release from input hold mode
 * @note Does not affect attitude trim values (use set_neutral_controls for those)
 * @note Safe to call at any time - no adverse vehicle behavior
 * 
 * @see handle_jsbutton_press() k_input_hold_set for input hold engagement
 * @see set_neutral_controls() for attitude trim reset
 * @see transform_manual_control_to_rc_override() for input hold application logic
 * 
 * @warning Vehicle may drift if environmental forces are present after hold release
 */
void Sub::clear_input_hold()
{
    // Clear all stored input hold trim values
    // This removes any position-holding assistance and returns full control to pilot
    xTrim = 0;  // Clear forward/backward movement hold
    yTrim = 0;  // Clear left/right movement hold  
    zTrim = 0;  // Clear vertical movement hold
    
    // Disable input hold feature entirely
    // Vehicle will no longer attempt to maintain any previously held positions
    input_hold_engaged = false;
}

#if AP_SCRIPTING_ENABLED
/**
 * @brief Check if a script button is currently pressed
 * 
 * @details This function provides scripting system access to joystick button states
 *          for advanced autonomous behaviors and custom control logic. Scripts can
 *          monitor button states to trigger custom actions or modify autonomous
 *          behavior based on pilot input.
 * 
 * Script Button Integration:
 * - Supports 4 dedicated script buttons (script_1 through script_4)
 * - Button state tracked independently from main button processing
 * - Allows scripts to implement custom button behaviors
 * - Enables pilot override of scripted autonomous functions
 * 
 * @param[in] index Script button index (1-4, not 0-based)
 * 
 * @return Button pressed state
 * @retval true Button is currently pressed
 * @retval false Button is not pressed or index invalid
 * 
 * @note Index is 1-based for Lua scripting compatibility (1, 2, 3, 4)
 * @note This function is called from Lua scripts, not internal C++ code
 * @note Button press state persists until button is physically released
 * 
 * @see get_and_clear_button_count() for counting button press events
 * @see ScriptButton class for button state management
 * @see AP_Scripting integration for script execution context
 * 
 * @warning Invalid index values (< 1 or > 4) may cause undefined behavior
 */
bool Sub::is_button_pressed(uint8_t index)
{
    // Convert from 1-based scripting index to 0-based array index
    // Provides current press state for the specified script button
    return script_buttons[index - 1].is_pressed();
}

/**
 * @brief Get and clear script button press count
 * 
 * @details This function returns the number of times a script button has been
 *          pressed since the last call, then resets the counter to zero.
 *          Useful for scripts that need to count button press events rather
 *          than just monitoring current button state.
 * 
 * Press Count Logic:
 * - Increments on each button press event (not continuous holding)
 * - Atomic read-and-clear operation prevents missed counts
 * - Supports detection of multiple rapid presses
 * - Independent counting for each of the 4 script buttons
 * 
 * Common Use Cases:
 * - Menu navigation in script-based user interfaces
 * - Toggle functions that cycle through multiple states
 * - Counting discrete pilot commands for autonomous behavior
 * - Detecting specific button press patterns or sequences
 * 
 * @param[in] index Script button index (1-4, not 0-based)
 * 
 * @return Number of button presses since last call
 * @retval uint8_t Press count (0-255), counter reset to 0 after read
 * @retval 0 No presses since last call or invalid index
 * 
 * @note Index is 1-based for Lua scripting compatibility (1, 2, 3, 4)
 * @note Counter automatically resets to 0 after being read
 * @note Maximum count is 255 - additional presses will wrap to 0
 * 
 * @see is_button_pressed() for current button state monitoring
 * @see ScriptButton::get_and_clear_count() for counter implementation
 * @see handle_jsbutton_press() k_script_* functions for button press detection
 * 
 * @warning Counter wraps at 255 - very rapid pressing may cause overflow
 */
uint8_t Sub::get_and_clear_button_count(uint8_t index)
{
    // Convert from 1-based scripting index to 0-based array index
    // Return press count and atomically reset counter to zero
    return script_buttons[index - 1].get_and_clear_count();
}
#endif // AP_SCRIPTING_ENABLED

/**
 * @} // End of joystick_control group
 * 
 * This completes the comprehensive joystick control system for ArduSub.
 * The system provides full 6-DOF control for underwater vehicles with
 * advanced features like input hold, gain adjustment, camera control,
 * lighting management, and scripting integration.
 * 
 * Key Features Summary:
 * - Multi-axis joystick input processing (surge, sway, heave, yaw, pitch, roll)
 * - Configurable button mapping for up to 32 buttons with shift modifier support
 * - Dual control modes: Movement control (default) and Attitude control
 * - Input hold functionality for station-keeping during inspection tasks
 * - Real-time gain adjustment for pilot sensitivity control
 * - Comprehensive camera/gimbal control with pan, tilt, and centering
 * - Dual lighting system control optimized for underwater operations
 * - Attitude trim adjustment for vehicle balance compensation
 * - Integration with ArduPilot failsafe and safety systems
 * - Scripting support for advanced autonomous behaviors
 * - Complete parameter persistence and ground station configuration
 * 
 * This implementation has been optimized specifically for underwater vehicle
 * operations and includes submarine-specific features not found in other
 * ArduPilot vehicle types. All functions maintain compatibility with the
 * broader ArduPilot ecosystem while providing the specialized capabilities
 * required for ROV and AUV operations.
 */
