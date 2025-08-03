# ArduSub User Extensions API Reference

## Overview

ArduSub provides comprehensive user extension interfaces enabling custom code integration, scripting automation, and submarine-specific behavior modification. This API reference documents the complete user extension framework including UserCode hooks, UserVariables declarations, scripting integration points, and customization frameworks specifically designed for underwater vehicle applications.

The user extension system operates within ArduSub's real-time control loops while maintaining safety and deterministic performance. All user code executes within the main vehicle control thread with precise timing guarantees essential for underwater operations.

## Architecture Overview

```mermaid
graph TB
    subgraph "ArduSub Core Vehicle"
        A[Sub Class Main Loop] --> B[User Hook Integration Points]
        B --> C[Scheduler Tasks]
        C --> D[Rate-Based Execution]
    end
    
    subgraph "User Extension Points"
        E[UserCode.cpp<br/>Hook Functions] --> F[Custom Initialization<br/>userhook_init()]
        E --> G[High-Rate Control<br/>userhook_FastLoop() 100Hz]
        E --> H[Medium-Rate Tasks<br/>userhook_50Hz(), userhook_MediumLoop()]
        E --> I[Low-Rate Operations<br/>userhook_SlowLoop(), userhook_SuperSlowLoop()]
    end
    
    subgraph "Scripting Framework"
        J[AP_Scripting Integration] --> K[Lua Script Execution]
        K --> L[ScriptButton Interface]
        L --> M[Vehicle State Access]
        M --> N[Parameter Manipulation]
    end
    
    subgraph "Custom Variables"
        O[UserVariables.h<br/>Global Declarations] --> P[User-Defined State]
        P --> Q[Sensor Integration]
        Q --> R[Custom Algorithms]
    end
    
    B --> E
    B --> J
    B --> O
```

## UserCode Hook System

### Overview

The UserCode system provides compile-time configurable hook points integrated directly into ArduSub's main control loops. These hooks enable custom code execution at precise intervals synchronized with vehicle control algorithms.

**Source:** `ArduSub/UserCode.cpp:1-45`

### Hook Function Reference

#### userhook_init()

```cpp
/**
 * @brief User initialization hook called once during vehicle startup
 * 
 * @details This hook executes after all core ArduSub systems have been initialized
 *          but before the main control loops begin. Use for one-time setup of custom
 *          hardware, variables, or algorithms.
 * 
 * @warning This function executes during critical startup sequence. Avoid
 *          time-consuming operations that could delay vehicle initialization.
 * 
 * @note Requires USERHOOK_INIT to be defined in build configuration
 * 
 * Source: ArduSub/UserCode.cpp:4-8
 */
#ifdef USERHOOK_INIT
void Sub::userhook_init()
{
    // User initialization code here
    // Called once at start-up after core system initialization
}
#endif
```

**Usage Example:**
```cpp
#ifdef USERHOOK_INIT
void Sub::userhook_init()
{
    // Initialize custom sensors
    custom_sensor.init();
    
    // Set initial values for user variables
    user_custom_mode = 0;
    user_sensor_offset = 0.0f;
    
    // Configure custom hardware interfaces
    hal.gpio->pinMode(CUSTOM_LED_PIN, HAL_GPIO_OUTPUT);
}
#endif
```

#### userhook_FastLoop()

```cpp
/**
 * @brief High-frequency user hook executed at 100Hz rate
 * 
 * @details Executes within the main control loop at 100Hz frequency, providing
 *          access to high-rate control algorithms and sensor processing.
 *          Ideal for custom attitude control, sensor fusion, or real-time
 *          feedback systems requiring precise timing.
 * 
 * @warning This hook executes in the critical control path. Total execution
 *          time must remain under 1ms to maintain loop timing integrity.
 *          Avoid blocking operations, dynamic memory allocation, or file I/O.
 * 
 * @note Timing budget: <1ms per execution
 * @note Real-time constraints: No blocking operations permitted
 * 
 * Source: ArduSub/UserCode.cpp:11-16
 */
#ifdef USERHOOK_FASTLOOP
void Sub::userhook_FastLoop()
{
    // High-frequency user code (100Hz)
    // Critical timing - keep execution time minimal
}
#endif
```

#### userhook_50Hz()

```cpp
/**
 * @brief Medium-high frequency user hook executed at 50Hz rate
 * 
 * @details Provides medium-frequency execution suitable for sensor processing,
 *          navigation algorithms, or control system updates that don't require
 *          the highest frequency execution.
 * 
 * @warning Maintains real-time execution constraints. Keep processing time
 *          under 2ms to avoid impacting control loop performance.
 * 
 * @note Timing budget: <2ms per execution
 * 
 * Source: ArduSub/UserCode.cpp:18-23
 */
#ifdef USERHOOK_50HZLOOP
void Sub::userhook_50Hz()
{
    // Medium-high frequency user code (50Hz)
}
#endif
```

#### userhook_MediumLoop()

```cpp
/**
 * @brief Medium frequency user hook executed at 10Hz rate
 * 
 * @details Suitable for navigation updates, sensor calibration, communication
 *          processing, or control algorithms that operate at moderate frequencies.
 *          Common use for telemetry processing and moderate-rate sensor updates.
 * 
 * @note Timing budget: <10ms per execution
 * 
 * Source: ArduSub/UserCode.cpp:25-30
 */
#ifdef USERHOOK_MEDIUMLOOP
void Sub::userhook_MediumLoop()
{
    // Medium frequency user code (10Hz)
}
#endif
```

#### userhook_SlowLoop()

```cpp
/**
 * @brief Low frequency user hook executed at 3.3Hz rate
 * 
 * @details Appropriate for low-rate operations such as parameter updates,
 *          diagnostics, logging operations, or housekeeping tasks that don't
 *          require frequent execution.
 * 
 * @note Timing budget: <30ms per execution
 * 
 * Source: ArduSub/UserCode.cpp:32-37
 */
#ifdef USERHOOK_SLOWLOOP
void Sub::userhook_SlowLoop()
{
    // Low frequency user code (3.3Hz)
}
#endif
```

#### userhook_SuperSlowLoop()

```cpp
/**
 * @brief Very low frequency user hook executed at 1Hz rate
 * 
 * @details Designed for very low-rate operations such as system health monitoring,
 *          parameter backup, status reporting, or maintenance tasks that execute
 *          once per second.
 * 
 * @note Timing budget: <100ms per execution
 * 
 * Source: ArduSub/UserCode.cpp:39-44
 */
#ifdef USERHOOK_SUPERSLOWLOOP
void Sub::userhook_SuperSlowLoop()
{
    // Very low frequency user code (1Hz)
}
#endif
```

### Hook Integration Architecture

The user hooks integrate seamlessly with ArduSub's scheduler system:

```mermaid
sequenceDiagram
    participant MS as Main Scheduler
    participant FC as Fast Control Loop
    participant MC as Medium Control Loop
    participant SC as Slow Control Loop
    participant UH as User Hooks
    
    MS->>FC: Execute 100Hz Tasks
    FC->>UH: userhook_FastLoop()
    UH-->>FC: Return (<1ms)
    FC->>MS: Continue Control Loop
    
    MS->>MC: Execute 50Hz Tasks
    MC->>UH: userhook_50Hz()
    UH-->>MC: Return (<2ms)
    
    MS->>MC: Execute 10Hz Tasks
    MC->>UH: userhook_MediumLoop()
    UH-->>MC: Return (<10ms)
    
    MS->>SC: Execute 3.3Hz Tasks
    SC->>UH: userhook_SlowLoop()
    UH-->>SC: Return (<30ms)
    
    MS->>SC: Execute 1Hz Tasks
    SC->>UH: userhook_SuperSlowLoop()
    UH-->>SC: Return (<100ms)
```

## UserVariables System

### Overview

The UserVariables system provides a standardized mechanism for declaring global variables accessible throughout the ArduSub codebase. These variables maintain state across execution cycles and provide data sharing between user hook functions.

**Source:** `ArduSub/UserVariables.h:1-20`

### Variable Declaration Framework

```cpp
/**
 * @brief User-defined global variable declarations
 * 
 * @details Declares global variables available throughout ArduSub execution context.
 *          Variables declared here are accessible from all user hooks and maintain
 *          state across control loop iterations.
 * 
 * @warning Variables declared here consume precious RAM resources on embedded
 *          flight controllers. Use appropriate data types and avoid large arrays.
 * 
 * @note Include hardware-specific conditionals using #if directives when
 *       variables are only needed for specific sensor configurations.
 * 
 * Source: ArduSub/UserVariables.h:1-20
 */
#ifdef USERHOOK_VARIABLES

// Example: Wii camera integration variables
#if WII_CAMERA == 1
    AP_Float wii_min_x;   ///< Minimum X coordinate for Wii camera detection
    AP_Float wii_max_x;   ///< Maximum X coordinate for Wii camera detection
    AP_Float wii_min_y;   ///< Minimum Y coordinate for Wii camera detection
    AP_Float wii_max_y;   ///< Maximum Y coordinate for Wii camera detection
#endif

// Add custom user variables here:
// Example variable declarations:
// float user_sensor_value;        ///< Current sensor reading
// uint32_t user_last_update_ms;   ///< Last sensor update timestamp
// bool user_system_armed;         ///< Custom arming state flag

#endif
```

### Variable Usage Patterns

#### Sensor Integration Variables

```cpp
#ifdef USERHOOK_VARIABLES
    float custom_depth_offset;      ///< User-calibrated depth sensor offset (meters)
    float custom_temperature;       ///< External temperature sensor reading (°C)
    uint32_t custom_sensor_update_ms; ///< Last sensor update timestamp
    bool custom_leak_detected;      ///< Custom leak detection state
    Vector3f custom_current_vector;  ///< Estimated current flow vector (m/s)
#endif
```

#### Control Algorithm Variables

```cpp
#ifdef USERHOOK_VARIABLES
    float user_pid_output;           ///< Custom PID controller output
    float user_setpoint;             ///< User-defined control setpoint
    float user_error_integral;       ///< Accumulated error for integral term
    uint32_t user_control_update_ms; ///< Control algorithm update timestamp
#endif
```

#### Mission and Navigation Variables

```cpp
#ifdef USERHOOK_VARIABLES
    Location user_target_location;   ///< Custom navigation target
    float user_target_depth;         ///< Desired depth setpoint (meters)
    bool user_mission_active;        ///< Custom mission execution state
    uint16_t user_waypoint_index;    ///< Current waypoint in custom mission
#endif
```

## Scripting Integration Framework

### Overview

ArduSub integrates with the ArduPilot Lua scripting framework, providing powerful automation capabilities and dynamic behavior modification without firmware recompilation. The scripting system operates with controlled access to vehicle state and parameters while maintaining safety boundaries.

### ScriptButton Interface

The ScriptButton class provides joystick button integration for Lua scripts:

```cpp
/**
 * @brief Joystick button interface for Lua scripting integration
 * 
 * @details Provides dual-mode button access supporting both state checking and
 *          event counting paradigms. Essential for user input processing in
 *          automated submarine operations.
 * 
 * Source: ArduSub/script_button.h:7-34
 */
class ScriptButton {
public:
    /**
     * @brief Default constructor initializing button state
     * 
     * Initializes button to unpressed state with zero event count.
     */
    ScriptButton(): pressed(false), count(0) {}

    /**
     * @brief Register button press event
     * 
     * @details Called internally when MANUAL_CONTROL message indicates
     *          button press. Increments event counter and sets pressed state.
     * 
     * @warning Internal use only - called by joystick message handlers
     */
    void press();

    /**
     * @brief Register button release event
     * 
     * @details Called internally when button is released. Clears pressed
     *          state while preserving event count for script access.
     * 
     * @warning Internal use only - called by joystick message handlers
     */
    void release();

    /**
     * @brief Check current button state
     * 
     * @return true if button currently pressed, false otherwise
     * 
     * @details Returns instantaneous button state as of most recent
     *          MANUAL_CONTROL message. Suitable for scripts requiring
     *          continuous button state monitoring.
     * 
     * @note State reflects button condition at last message reception,
     *       not real-time hardware state
     */
    bool is_pressed() const WARN_IF_UNUSED;

    /**
     * @brief Get current event count without clearing
     * 
     * @return Number of button press events since last clear
     * 
     * @details Returns accumulated press count without affecting internal
     *          counter. Use for monitoring button activity without consuming events.
     */
    uint8_t get_count() const WARN_IF_UNUSED;

    /**
     * @brief Clear accumulated event count
     * 
     * @details Resets internal press counter to zero. Use after processing
     *          button events to prepare for next event cycle.
     */
    void clear_count();

    /**
     * @brief Get and clear event count atomically
     * 
     * @return Number of button press events since last call
     * 
     * @details Atomically returns current press count and resets counter to zero.
     *          Preferred method for event-based button processing in scripts.
     * 
     * @note This is the primary interface for Lua script button event handling
     */
    uint8_t get_and_clear_count();

private:
    bool pressed;      ///< Current button state (true = pressed)
    uint8_t count;     ///< Accumulated press events since last clear
};
```

### Scripting Integration Points

ArduSub provides four configurable script buttons accessible through the Lua scripting interface:

```cpp
/**
 * @brief Script-accessible button array for joystick integration
 * 
 * @details Provides four independently configurable buttons for Lua script
 *          automation. Each button supports both state checking and event
 *          counting paradigms for flexible user input processing.
 * 
 * Source: ArduSub/Sub.h:636-638
 */
#if AP_SCRIPTING_ENABLED
    ScriptButton script_buttons[4];  ///< Four configurable script buttons
#endif // AP_SCRIPTING_ENABLED
```

### Script Access Methods

ArduSub exposes the following methods for Lua script button access:

```cpp
/**
 * @brief Check script button pressed state (Lua interface)
 * 
 * @param index Button index (1-4 for Lua, internally 0-3)
 * @return true if specified button currently pressed
 * 
 * @details Lua-accessible interface for checking instantaneous button state.
 *          Index uses Lua convention (1-based) rather than C++ convention (0-based).
 * 
 * @warning Index must be in range 1-4, invalid indices return false
 * 
 * Source: ArduSub/Sub.h:652
 */
bool is_button_pressed(uint8_t index);

/**
 * @brief Get and clear script button event count (Lua interface)
 * 
 * @param index Button index (1-4 for Lua, internally 0-3)
 * @return Number of press events since last call for this button
 * 
 * @details Lua-accessible interface for event-based button processing.
 *          Atomically returns press count and resets counter for specified button.
 * 
 * @warning Index must be in range 1-4, invalid indices return 0
 * 
 * Source: ArduSub/Sub.h:655
 */
uint8_t get_and_clear_button_count(uint8_t index);
```

### Lua Script Integration Example

```lua
-- Example Lua script demonstrating button integration
local button_1_pressed = false
local button_2_count = 0

function update()
    -- Check instantaneous button state
    if sub:is_button_pressed(1) and not button_1_pressed then
        gcs:send_text(6, "Button 1 pressed - executing custom action")
        button_1_pressed = true
        
        -- Custom submarine action
        execute_custom_maneuver()
    elseif not sub:is_button_pressed(1) then
        button_1_pressed = false
    end
    
    -- Process button events
    local button_2_events = sub:get_and_clear_button_count(2)
    if button_2_events > 0 then
        button_2_count = button_2_count + button_2_events
        gcs:send_text(6, string.format("Button 2 pressed %d times (total: %d)", 
                                     button_2_events, button_2_count))
    end
    
    return update, 100  -- Run at 10Hz
end

function execute_custom_maneuver()
    -- Custom submarine behavior implementation
    local current_mode = sub:get_mode()
    if current_mode == sub.mode.GUIDED then
        -- Implement custom guided mode behavior
        sub:set_target_location(custom_waypoint)
    end
end

return update()
```

## Advanced Customization Frameworks

### Submarine-Specific Extension Opportunities

ArduSub's architecture provides numerous extension points tailored for underwater vehicle operations:

#### Depth Control Customization

```cpp
// Custom depth control algorithm integration
#ifdef USERHOOK_MEDIUMLOOP
void Sub::userhook_MediumLoop()
{
    if (sub.control_mode == Mode::Number::ALT_HOLD) {
        // Implement custom depth hold algorithm
        float custom_depth_error = user_target_depth - sub.get_alt_rel();
        float custom_depth_output = calculate_custom_depth_pid(custom_depth_error);
        
        // Apply custom output (example - requires careful integration)
        // sub.attitude_control->set_throttle_out(custom_depth_output, true, g.throttle_filt);
    }
}
#endif
```

#### Leak Detection Enhancement

```cpp
// Enhanced leak detection with custom sensors
#ifdef USERHOOK_SLOWLOOP
void Sub::userhook_SlowLoop()
{
    // Read custom leak detection sensors
    float custom_moisture_level = read_custom_moisture_sensor();
    
    if (custom_moisture_level > CUSTOM_LEAK_THRESHOLD) {
        custom_leak_detected = true;
        
        // Trigger custom leak response
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Custom leak detector triggered!");
        
        // Could integrate with ArduSub's failsafe system
        // (requires careful implementation to avoid conflicts)
    }
}
#endif
```

#### Current Estimation and Compensation

```cpp
// Water current estimation and compensation
#ifdef USERHOOK_FASTLOOP
void Sub::userhook_FastLoop()
{
    // Estimate current based on GPS vs. dead-reckoning position
    if (sub.gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
        Vector3f estimated_current = estimate_water_current();
        
        // Apply current compensation to navigation
        if (sub.control_mode == Mode::Number::GUIDED || 
            sub.control_mode == Mode::Number::AUTO) {
            apply_current_compensation(estimated_current);
        }
    }
}
#endif
```

### Safety Considerations for User Extensions

#### Real-Time Constraints

```cpp
/**
 * @warning User hook timing constraints for underwater safety
 * 
 * Critical timing requirements for each hook:
 * - userhook_FastLoop(): <1ms total execution time
 * - userhook_50Hz(): <2ms total execution time  
 * - userhook_MediumLoop(): <10ms total execution time
 * - userhook_SlowLoop(): <30ms total execution time
 * - userhook_SuperSlowLoop(): <100ms total execution time
 * 
 * Exceeding these limits can cause:
 * - Control loop timing failures
 * - Vehicle instability underwater
 * - Failsafe activation
 * - Mission abort conditions
 */
```

#### Variable Safety Guidelines

```cpp
/**
 * @warning Memory usage considerations for embedded flight controllers
 * 
 * RAM constraints on typical ArduSub flight controllers:
 * - STM32F4: 192KB total RAM (significant portions reserved for core systems)
 * - STM32H7: 1MB total RAM (more headroom but still constrained)
 * 
 * Guidelines:
 * - Use appropriate data types (float vs. double, uint16_t vs. uint32_t)
 * - Avoid large static arrays in UserVariables.h
 * - Consider using AP_Float/AP_Int32 for parameters that need persistence
 * - Monitor stack usage in deeply nested custom functions
 */
```

#### Integration Safety Protocols

```cpp
/**
 * @warning Safety protocols for submarine operations
 * 
 * Critical safety considerations:
 * 1. Never override safety-critical systems (leak detection, pressure monitoring)
 * 2. Always validate sensor inputs before acting on them
 * 3. Implement proper error handling for custom algorithms
 * 4. Test thoroughly in SITL before deploying to real hardware
 * 5. Provide emergency stop mechanisms for custom behaviors
 * 6. Document all custom modifications for safety review
 */
```

## Extension Integration Procedures

### Build Configuration

To enable user extensions, add the following definitions to your build configuration:

```cpp
// In ardupilot/ArduSub/config.h or build configuration
#define USERHOOK_INIT 1         // Enable initialization hook
#define USERHOOK_FASTLOOP 1     // Enable 100Hz hook
#define USERHOOK_50HZLOOP 1     // Enable 50Hz hook  
#define USERHOOK_MEDIUMLOOP 1   // Enable 10Hz hook
#define USERHOOK_SLOWLOOP 1     // Enable 3.3Hz hook
#define USERHOOK_SUPERSLOWLOOP 1 // Enable 1Hz hook
#define USERHOOK_VARIABLES 1    // Enable user variables
```

### Testing and Validation

1. **SITL Testing**: Always test custom extensions in Software-In-The-Loop simulation first:
   ```bash
   cd ardupilot/ArduSub
   sim_vehicle.py --console --map --gdb
   ```

2. **Timing Validation**: Monitor execution times using ArduSub's performance monitoring:
   ```cpp
   // In user hooks, monitor execution time
   uint32_t start_time = AP_HAL::micros();
   
   // Your custom code here
   
   uint32_t execution_time = AP_HAL::micros() - start_time;
   if (execution_time > 1000) { // 1ms threshold for FastLoop
       gcs().send_text(MAV_SEVERITY_WARNING, 
                      "User hook exceeded timing budget: %u us", execution_time);
   }
   ```

3. **Safety Validation**: Verify that custom code doesn't interfere with critical systems:
   - Test all failsafe scenarios with user code active
   - Validate leak detection still functions properly
   - Ensure emergency surface procedures work correctly
   - Test depth limiting and pressure monitoring

### Documentation Requirements

When implementing user extensions, maintain documentation including:

1. **Function Documentation**: Use Doxygen-style comments for all custom functions
2. **Safety Analysis**: Document safety implications of modifications
3. **Testing Reports**: Maintain records of SITL and hardware testing
4. **Integration Notes**: Document interaction with core ArduSub systems
5. **Performance Analysis**: Record timing measurements and resource usage

## Conclusion

ArduSub's user extension framework provides powerful customization capabilities while maintaining the safety and reliability requirements of underwater vehicle operations. The combination of compile-time hooks, user variables, and scripting integration enables sophisticated custom behaviors without compromising core system integrity.

Always prioritize safety when developing user extensions, thoroughly test in simulation, and maintain comprehensive documentation of all modifications. The underwater environment presents unique challenges that require careful consideration of system integration and failsafe behavior.

For additional examples and reference implementations, see:
- [ArduSub Examples Directory](../examples/README.md)
- [API Usage Examples](../examples/api_usage_examples.md)
- [Safety Procedures](../examples/safety_procedures.md)

## References

- Source: `ArduSub/UserCode.cpp` - User hook implementations and examples
- Source: `ArduSub/UserVariables.h` - User variable declarations and examples  
- Source: `ArduSub/Sub.h:445-450` - User hook method declarations
- Source: `ArduSub/Sub.h:636-661` - Scripting integration interfaces
- Source: `ArduSub/script_button.h` - ScriptButton class implementation
- ArduPilot Lua Scripting Documentation - Advanced scripting capabilities and examples
- ArduSub Safety Systems Documentation - Integration with failsafe mechanisms