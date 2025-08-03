# ArduCopter External Control API

## Overview

The ArduCopter External Control API provides a standardized interface for external systems such as companion computers, AI systems, and advanced autonomy software to control vehicle behavior through validated command pathways. This API enables integration with sophisticated autonomous systems while maintaining ArduCopter's core safety oversight and monitoring capabilities.

### Key Features

- **Velocity Control**: Set linear velocity and yaw rate commands for smooth trajectory following
- **Position Control**: Command global position targets with integrated guided mode behavior  
- **Safety Integration**: Built-in safety validation and authorization requirements
- **Real-time Performance**: Optimized for real-time control applications with minimal latency
- **Seamless Integration**: Designed for companion computer and scripting system integration

### Interface Location

**Header File**: [`ArduCopter/AP_ExternalControl_Copter.h`](../AP_ExternalControl_Copter.h)  
**Implementation**: [`ArduCopter/AP_ExternalControl_Copter.cpp`](../AP_ExternalControl_Copter.cpp)  
**Base Class**: [`libraries/AP_ExternalControl/AP_ExternalControl.h`](../../libraries/AP_ExternalControl/AP_ExternalControl.h)

## Safety Requirements and Authorization

### Critical Safety Constraints

The External Control API implements strict safety validation to prevent unauthorized or unsafe vehicle commands:

1. **Vehicle State Validation**: All commands require the vehicle to be in **Guided Mode** and **Armed**
2. **Real-time Monitoring**: External control commands are continuously validated against flight safety parameters
3. **Failsafe Integration**: External control interfaces integrate with ArduCopter's comprehensive failsafe systems
4. **Command Validation**: All position and velocity commands undergo range checking and feasibility validation

### Authorization Requirements

```cpp
/**
 * @brief Check if vehicle is ready for external control commands
 * @return true if vehicle is in guided mode and armed, false otherwise
 * 
 * @details This method validates that the vehicle is in the correct state to
 *          accept external control commands. Both guided mode and armed state
 *          are required for safety.
 * 
 * @warning External control commands will be rejected if this check fails
 * @see set_linear_velocity_and_yaw_rate() for velocity control
 * @see set_global_position() for position control
 */
bool ready_for_external_control();
```

**Required Conditions:**
- **Flight Mode**: Vehicle must be in Guided Mode (`mode_guided`)
- **Arming State**: Vehicle must be armed (`motors->armed()`)
- **Safety Systems**: All safety interlocks must be satisfied

## API Reference

### Class Definition

```cpp
/**
 * @class AP_ExternalControl_Copter
 * @brief ArduCopter-specific external control interface implementation
 * 
 * @details Provides copter-specific implementation of external control commands
 *          including velocity control and position targeting. Inherits from
 *          AP_ExternalControl base class with vehicle-specific optimizations.
 * 
 * @note Compile-time enabled when AP_EXTERNAL_CONTROL_ENABLED is defined
 * @warning All external control commands bypass pilot input - ensure proper
 *          safety monitoring and override mechanisms are implemented
 */
class AP_ExternalControl_Copter : public AP_ExternalControl
```

### Velocity Control Interface

#### set_linear_velocity_and_yaw_rate()

```cpp
/**
 * @brief Set linear velocity and yaw rate commands for vehicle control
 * 
 * @param linear_velocity 3D velocity vector in earth frame, NED [m/s]
 * @param yaw_rate_rads Yaw rate command in earth frame [rad/s], pass NaN to not control yaw
 * @return true if command accepted and applied, false if rejected
 * 
 * @details Commands the vehicle to maintain the specified velocity vector while
 *          optionally controlling yaw rate. Velocity is specified in the earth-fixed
 *          North-East-Down (NED) coordinate frame. The implementation automatically
 *          converts to ArduCopter's internal North-East-Up (NEU) representation.
 * 
 * @section coordinate_frames Coordinate Frame Conversion
 * 
 * Input: NED (North-East-Down) [m/s]
 * - X: North (positive = north)
 * - Y: East (positive = east)  
 * - Z: Down (positive = down)
 * 
 * Internal: NEU (North-East-Up) [cm/s]
 * - X: North (positive = north)
 * - Y: East (positive = east)
 * - Z: Up (positive = up, opposite of input Z)
 * 
 * @section yaw_control Yaw Rate Control
 * 
 * - **Active Yaw Control**: Pass finite yaw_rate_rads value to control yaw
 * - **Yaw Hold**: Pass NaN to maintain current heading
 * - **Rate Limits**: Yaw rate is internally limited by vehicle configuration
 * 
 * @section safety_validation Safety Validation
 * 
 * Commands are validated against:
 * - Vehicle arming state (must be armed)
 * - Flight mode (must be in guided mode)
 * - Velocity magnitude limits (configurable safety bounds)
 * - Control authority availability
 * 
 * @warning High velocity commands may be rejected if they exceed safety limits
 *          or if vehicle is not properly configured for autonomous operation
 * 
 * @note Command is applied immediately if validation passes, with smooth
 *       integration into the guided mode velocity controller
 * 
 * @example
 * ```cpp
 * // Command 2 m/s north, 1 m/s east, 0.5 m/s down, 0.1 rad/s yaw rate
 * Vector3f velocity(2.0f, 1.0f, 0.5f);  // NED frame [m/s]
 * float yaw_rate = 0.1f;                 // [rad/s]
 * 
 * if (external_control.set_linear_velocity_and_yaw_rate(velocity, yaw_rate)) {
 *     // Command accepted and applied
 * } else {
 *     // Command rejected - check vehicle state and safety requirements
 * }
 * 
 * // Command velocity without yaw control (maintain current heading)
 * if (external_control.set_linear_velocity_and_yaw_rate(velocity, NAN)) {
 *     // Velocity command applied, yaw held constant
 * }
 * ```
 * 
 * @see ready_for_external_control() for validation requirements
 * @see copter.mode_guided.set_velocity() for internal velocity control implementation
 * @see Technical Specification: Section 2.2.1 Flight Control System Requirements
 */
bool set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity, float yaw_rate_rads) override WARN_IF_UNUSED;
```

### Position Control Interface

#### set_global_position()

```cpp
/**
 * @brief Set global position target for vehicle navigation
 * 
 * @param loc Target location in global coordinates with altitude reference
 * @return true if position target accepted and applied, false if rejected
 * 
 * @details Commands the vehicle to navigate to the specified global position
 *          using standard guided mode behavior. The position target integrates
 *          with ArduCopter's waypoint navigation system and supports all
 *          standard altitude reference frames.
 * 
 * @section location_format Location Format Requirements
 * 
 * The Location parameter must specify:
 * - **Latitude**: Global latitude in degrees (WGS84)
 * - **Longitude**: Global longitude in degrees (WGS84)  
 * - **Altitude**: Target altitude in specified reference frame
 * - **Altitude Frame**: Reference frame for altitude (relative, absolute, or terrain)
 * 
 * @section altitude_frames Supported Altitude Reference Frames
 * 
 * | Frame Type | Description | Use Case |
 * |------------|-------------|----------|
 * | **Relative** | Height above home/launch point | Standard autonomous operations |
 * | **Absolute** | Mean Sea Level (MSL) altitude | Coordination with ATC/other aircraft |
 * | **Terrain** | Height above ground level | Terrain following missions |
 * 
 * @section navigation_behavior Navigation Behavior
 * 
 * The vehicle will:
 * 1. Validate the target position for reachability and safety
 * 2. Plan an efficient flight path to the target location
 * 3. Execute autonomous navigation with obstacle avoidance (if enabled)
 * 4. Maintain position at the target until new commands are received
 * 
 * @section safety_validation Safety Validation
 * 
 * Position commands are validated against:
 * - Geofence boundaries (if configured)
 * - Maximum flight distance limits
 * - Altitude restrictions and regulatory limits
 * - Terrain clearance requirements
 * - Battery capacity for return journey
 * 
 * @warning Position targets outside geofence boundaries or beyond vehicle
 *          capability limits will be rejected for safety
 * 
 * @note Navigation accuracy depends on GPS quality and EKF health. RTK GPS
 *       can provide centimeter-level precision for critical applications.
 * 
 * @example
 * ```cpp
 * // Create target location: 37.7749° N, 122.4194° W, 100m above home
 * Location target_location;
 * target_location.lat = 377749000;  // Latitude in 1e7 degrees
 * target_location.lng = -1224194000; // Longitude in 1e7 degrees  
 * target_location.alt = 10000;      // Altitude in cm (100m)
 * target_location.set_alt_frame(Location::AltFrame::ABOVE_HOME);
 * 
 * if (external_control.set_global_position(target_location)) {
 *     // Position target accepted, vehicle will navigate autonomously
 * } else {
 *     // Target rejected - check geofence, altitude limits, and vehicle state
 * }
 * ```
 * 
 * @see ready_for_external_control() for validation requirements
 * @see copter.set_target_location() for internal position control implementation  
 * @see Location class for coordinate format specifications
 * @see Technical Specification: Section 2.2.2 Mission Planning & Execution Requirements
 */
bool set_global_position(const Location& loc) override WARN_IF_UNUSED;
```

## Integration Patterns

### Companion Computer Integration

The External Control API is designed for seamless integration with companion computers running advanced autonomy software:

#### MAVLink Integration

```cpp
/**
 * @section mavlink_integration MAVLink Protocol Integration
 * 
 * External control commands can be sent via MAVLink protocol using:
 * - SET_POSITION_TARGET_GLOBAL_INT: Global position commands
 * - SET_POSITION_TARGET_LOCAL_NED: Local velocity commands
 * - SET_ATTITUDE_TARGET: Attitude and rate commands
 * 
 * MAVLink commands are automatically routed to the external control interface
 * when the vehicle is in guided mode, providing protocol transparency.
 */
```

#### DDS/ROS 2 Integration

```cpp
/**
 * @section dds_integration DDS/ROS 2 Integration Pattern
 * 
 * The external control interface integrates with ROS 2 through the DDS bridge:
 * 
 * 1. **Velocity Commands**: geometry_msgs/Twist → set_linear_velocity_and_yaw_rate()
 * 2. **Position Commands**: geometry_msgs/PoseStamped → set_global_position()
 * 3. **Status Monitoring**: Vehicle state published via nav_msgs/Odometry
 * 
 * This enables direct integration with ROS 2 navigation stacks and
 * autonomous planning algorithms.
 */
```

### Scripting System Integration

```lua
-- Lua scripting integration example
function velocity_control_example()
    -- Check if external control is available
    if not external_control:ready_for_external_control() then
        gcs:send_text(6, "External control not ready")
        return
    end
    
    -- Create velocity command: 1 m/s north, 0.5 m/s east, maintain altitude
    local velocity = Vector3f(1.0, 0.5, 0.0)  -- NED frame [m/s]
    local yaw_rate = 0.0  -- Hold current heading [rad/s]
    
    if external_control:set_linear_velocity_and_yaw_rate(velocity, yaw_rate) then
        gcs:send_text(6, "Velocity command accepted")
    else
        gcs:send_text(6, "Velocity command rejected")
    end
end
```

## Error Handling and Diagnostics

### Command Rejection Scenarios

External control commands may be rejected for the following reasons:

| Rejection Reason | Condition | Resolution |
|-----------------|-----------|------------|
| **Not Ready** | Vehicle not in guided mode or disarmed | Switch to guided mode and arm vehicle |
| **Safety Violation** | Command exceeds safety limits | Reduce command magnitude or check parameters |
| **Geofence Breach** | Target outside configured boundaries | Modify target or adjust geofence settings |
| **Navigation Failure** | GPS loss or EKF unhealthy | Wait for GPS recovery or land safely |

### Diagnostic Methods

```cpp
/**
 * @section diagnostics Diagnostic and Monitoring Methods
 * 
 * Monitor external control status through:
 * - ready_for_external_control(): Check if commands will be accepted
 * - MAVLink HEARTBEAT: Monitor vehicle mode and status
 * - EKF status messages: Validate navigation system health
 * - Battery status: Ensure sufficient power for operations
 */
```

### Comprehensive Error Handling Example

```cpp
class ExternalControlManager {
public:
    bool send_velocity_command(const Vector3f& velocity, float yaw_rate) {
        // Pre-flight validation
        if (!external_control.ready_for_external_control()) {
            log_error("Vehicle not ready for external control");
            return handle_not_ready_error();
        }
        
        // Command validation
        if (velocity.length() > MAX_VELOCITY_MS) {
            log_error("Velocity command exceeds safety limits");
            return false;
        }
        
        // Send command with retry logic
        int retry_count = 0;
        while (retry_count < MAX_RETRIES) {
            if (external_control.set_linear_velocity_and_yaw_rate(velocity, yaw_rate)) {
                log_info("Velocity command accepted");
                return true;
            }
            
            // Brief delay before retry
            delay(RETRY_DELAY_MS);
            retry_count++;
        }
        
        log_error("Velocity command failed after retries");
        return false;
    }
    
private:
    bool handle_not_ready_error() {
        // Check specific failure conditions
        if (!copter.motors->armed()) {
            log_error("Vehicle not armed - arm before external control");
            return false;
        }
        
        if (!copter.flightmode->in_guided_mode()) {
            log_error("Vehicle not in guided mode - switch mode");
            return false;
        }
        
        return false;
    }
};
```

## Performance Considerations

### Real-time Requirements

- **Command Latency**: External control commands are processed within the main control loop (400Hz typical)
- **Update Rate**: Commands can be sent at rates up to 50Hz for smooth trajectory control
- **Processing Overhead**: Minimal computational overhead for real-time performance

### Resource Usage

- **Memory Footprint**: ~1KB RAM for external control interface
- **CPU Usage**: <1% additional CPU load for command processing
- **Communication Bandwidth**: Commands integrate with existing MAVLink/DDS streams

## Safety Guidelines

### Operational Safety

1. **Always Monitor Vehicle State**: Continuously verify that the vehicle remains in guided mode and armed
2. **Implement Command Timeouts**: Stop sending commands if no response received within reasonable time
3. **Validate Command Parameters**: Check velocity and position commands against operational limits
4. **Monitor Battery Status**: Ensure sufficient power for mission completion and safe return
5. **Implement Emergency Stop**: Provide immediate mechanism to halt external control and return manual control

### Development Safety

1. **Test in Simulation**: Validate all external control logic in SITL before hardware testing
2. **Progressive Testing**: Start with simple commands before attempting complex maneuvers
3. **Fail-Safe Implementation**: Design external control systems to fail safely if communication is lost
4. **Parameter Validation**: Always validate parameters before sending commands to vehicle

## Technical Specifications

### Coordinate Systems

- **Input Frame**: Earth-fixed North-East-Down (NED)
- **Internal Frame**: North-East-Up (NEU) with automatic conversion
- **Units**: Velocity in [m/s], positions in degrees/meters, rates in [rad/s]

### Update Rates

- **Command Processing**: 400Hz main loop integration
- **Position Controller**: 50Hz typical update rate
- **Velocity Controller**: 50-100Hz update rate
- **Maximum Command Rate**: 50Hz recommended for smooth control

### Integration Points

- **Guided Mode Controller**: `copter.mode_guided.set_velocity()`
- **Position Target**: `copter.set_target_location()`
- **Safety Validation**: `ready_for_external_control()`
- **Communication**: MAVLink and DDS protocol support

## References

### Source Files
- **Interface Definition**: `ArduCopter/AP_ExternalControl_Copter.h`
- **Implementation**: `ArduCopter/AP_ExternalControl_Copter.cpp`
- **Base Class**: `libraries/AP_ExternalControl/AP_ExternalControl.h`
- **Vehicle Integration**: `ArduCopter/Copter.h:880`

### Related Documentation
- **Flight Mode Reference**: ArduCopter Guided Mode Documentation
- **MAVLink Integration**: ArduPilot MAVLink Protocol Guide
- **Safety Systems**: ArduCopter Failsafe Configuration Guide
- **Parameter Reference**: Complete ArduCopter Parameter List

### Technical Specifications
- **Section 2.2.1**: Flight Control System Requirements
- **Section 2.2.2**: Mission Planning & Execution Requirements  
- **Section 5.4.1**: Multi-level Observability Approach
- **Section 6.3**: Integration Architecture

---

**Note**: This API is safety-critical autonomous vehicle control software. All implementations must be thoroughly tested and validated. Incorrect usage may result in vehicle loss, property damage, or personal injury.

**Version**: ArduCopter 4.7+  
**Last Updated**: 2024  
**Maintainer**: ArduPilot Development Team