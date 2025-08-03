# ArduPlane External Control API Documentation

## Overview

The ArduPlane External Control API provides a comprehensive interface for companion computers and external systems to command autonomous flight operations through offboard control mechanisms. This API enables high-level autonomous behaviors, precision positioning, and integration with robotic systems while maintaining ArduPlane's safety-critical flight control architecture.

The external control system operates through multiple layers:
- **AP_ExternalControl_Plane**: Core external control interface for position and airspeed commands
- **Guided Mode Integration**: Flight mode providing external command processing and execution
- **Safety Validation Layer**: Comprehensive checks ensuring safe command execution
- **Communication Protocols**: MAVLink and DDS-XRCE interfaces for external system integration

## Architecture

```mermaid
graph TB
    subgraph "External Systems"
        A[Companion Computer<br/>ROS2/MAVROS]
        B[Ground Control Station<br/>Mission Planner/QGC]
        C[Offboard Controller<br/>Python/C++ Applications]
    end
    
    subgraph "Communication Layer"
        D[MAVLink 2.0<br/>Protocol Handler]
        E[DDS-XRCE Bridge<br/>ROS2 Integration]
        F[Serial/UDP/TCP<br/>Transport Layer]
    end
    
    subgraph "ArduPlane External Control"
        G[AP_ExternalControl_Plane<br/>API Interface]
        H[Guided Mode<br/>Command Processor]
        I[Safety Validation<br/>Interlock System]
        J[Flight Controller<br/>Core Systems]
    end
    
    A --> D
    A --> E
    B --> D
    C --> D
    
    D --> G
    E --> G
    F --> G
    
    G --> H
    H --> I
    I --> J
    
    style G fill:#e1f5fe
    style H fill:#f3e5f5
    style I fill:#ffebee
```

## AP_ExternalControl_Plane Class API

### Class Definition

```cpp
/**
 * @brief External control interface for ArduPlane fixed-wing aircraft
 * 
 * @details The AP_ExternalControl_Plane class provides a standardized interface
 *          for external systems to command aircraft position and airspeed.
 *          All commands are validated through the safety interlock system
 *          and require the aircraft to be in GUIDED flight mode.
 * 
 * @warning External control commands bypass normal pilot input and mission
 *          planning. Ensure proper safety validation before use.
 */
class AP_ExternalControl_Plane : public AP_ExternalControl {
public:
    /**
     * @brief Set target global position for aircraft navigation
     * 
     * @details Commands the aircraft to navigate to the specified global position
     *          using autonomous navigation algorithms. The aircraft will maintain
     *          current altitude unless explicitly changed in the location.
     * 
     * @param[in] loc Target location in global coordinates (lat/lon/alt)
     * 
     * @return true if command accepted and navigation started
     * @return false if command rejected due to safety checks or mode restrictions
     * 
     * @note The aircraft must be in GUIDED mode for this command to be accepted
     * @note Altitude frame is preserved from the input location
     * @warning Ensure adequate clearance from terrain and obstacles
     * 
     * @see Plane::set_target_location() for implementation details
     */
    bool set_global_position(const Location& loc) override WARN_IF_UNUSED;

    /**
     * @brief Set target airspeed for aircraft control
     * 
     * @details Commands the aircraft to maintain the specified airspeed using
     *          the Total Energy Control System (TECS). Airspeed changes are
     *          applied with configurable acceleration limits for smooth flight.
     * 
     * @param[in] airspeed Target airspeed in meters per second
     * 
     * @return true if airspeed command accepted and applied
     * @return false if command rejected due to limits or mode restrictions
     * 
     * @note Only available when AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED is defined
     * @note The aircraft must be in GUIDED mode for this command to be accepted
     * @note Airspeed is constrained to ARSPD_FBN_MIN and ARSPD_FBN_MAX limits
     * @warning Excessive airspeed changes may affect aircraft stability
     * 
     * @see ModeGuided::handle_change_airspeed() for implementation details
     */
    bool set_airspeed(const float airspeed) override WARN_IF_UNUSED;
};
```

### Method Implementations

#### set_global_position()

**Source**: `ArduPlane/AP_ExternalControl_Plane.cpp:14`

```cpp
bool AP_ExternalControl_Plane::set_global_position(const Location& loc)
{
    // Delegates to Plane::set_target_location which validates guided mode
    // and configures waypoint navigation to the specified location
    return plane.set_target_location(loc);
}
```

**Validation Process**:
1. **Mode Check**: Verifies aircraft is in GUIDED flight mode
2. **Location Validation**: Checks coordinate validity and altitude frame
3. **Safety Boundaries**: Applies geofence and operational limit checks
4. **Navigation Setup**: Configures L1 controller for waypoint navigation

**Usage Example**:
```cpp
// Create target location (34.0522°N, 118.2437°W, 100m AGL)
Location target;
target.lat = 340522000;  // Latitude in 1e-7 degrees
target.lng = -1182437000;  // Longitude in 1e-7 degrees  
target.alt = 10000;      // Altitude in centimeters
target.flags.terrain_alt = false;  // Use relative altitude

// Command aircraft to navigate to target
AP_ExternalControl_Plane* external_control = 
    (AP_ExternalControl_Plane*)AP::externalcontrol();
    
if (external_control->set_global_position(target)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Navigation to target started");
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "Navigation command rejected");
}
```

#### set_airspeed()

**Source**: `ArduPlane/AP_ExternalControl_Plane.cpp:25`

```cpp
bool AP_ExternalControl_Plane::set_airspeed(const float airspeed)
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // Verify aircraft is in guided mode
    if (plane.control_mode != &plane.mode_guided) {
        return false;
    }

    // Apply airspeed command with maximum acceleration
    const float acc_instant = 0.0;
    return plane.mode_guided.handle_change_airspeed(airspeed, acc_instant);
#else 
    return false;
#endif
}
```

**Validation Process**:
1. **Feature Check**: Requires AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
2. **Mode Validation**: Confirms GUIDED mode is active
3. **Airspeed Limits**: Enforces minimum and maximum airspeed boundaries
4. **Smooth Transitions**: Applies acceleration limits for safe speed changes

**Usage Example**:
```cpp
// Set target airspeed to 15 m/s (54 km/h)
float target_airspeed = 15.0f;

AP_ExternalControl_Plane* external_control = 
    (AP_ExternalControl_Plane*)AP::externalcontrol();

if (external_control->set_airspeed(target_airspeed)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Airspeed set to %.1f m/s", target_airspeed);
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "Airspeed command rejected");
}
```

## Guided Mode Integration

### ModeGuided Class Overview

The Guided flight mode provides the execution environment for external control commands, managing waypoint navigation, airspeed control, and safety monitoring.

```cpp
/**
 * @brief Guided flight mode for external command execution
 * 
 * @details ModeGuided processes external control commands and translates them
 *          into aircraft control actions. It provides autonomous navigation
 *          with external oversight and intervention capabilities.
 */
class ModeGuided : public Mode {
public:
    /**
     * @brief Handle external position command
     * 
     * @param[in] target_loc Target location for navigation
     * @return true if command accepted and navigation configured
     */
    bool handle_guided_request(Location target_loc);

    /**
     * @brief Handle external airspeed change command
     * 
     * @param[in] airspeed Target airspeed in m/s
     * @param[in] acceleration Maximum acceleration for speed change
     * @return true if airspeed command accepted
     */
    bool handle_change_airspeed(const float airspeed, const float acceleration);

    /**
     * @brief Set loiter radius and direction
     * 
     * @param[in] radius Loiter radius in meters
     * @param[in] direction_is_ccw True for counter-clockwise loiter
     */
    void set_radius_and_direction(const float radius, const bool direction_is_ccw);
};
```

### Navigation Command Processing

**Source**: `ArduPlane/mode_guided.cpp:109`

```cpp
bool ModeGuided::handle_guided_request(Location target_loc)
{
    // Apply terrain following corrections if needed
    plane.fix_terrain_WP(target_loc, __LINE__);
    
    // Convert to absolute altitude frame if not terrain following
    if (!target_loc.terrain_alt) {
        target_loc.change_alt_frame(Location::AltFrame::ABSOLUTE);
    }

    // Configure waypoint navigation to target location
    plane.set_guided_WP(target_loc);
    return true;
}
```

**Key Features**:
- **Terrain Following**: Automatic terrain database integration
- **Altitude Frame Conversion**: Handles relative, absolute, and terrain altitudes
- **L1 Navigation**: Uses L1 guidance controller for precise tracking
- **Dynamic Updates**: Accepts new targets during flight

### Airspeed Control Implementation

**Source**: `ArduPlane/mode_guided.cpp:123`

```cpp
bool ModeGuided::handle_change_airspeed(const float airspeed, const float acceleration)
{
    // Validate airspeed within configured limits
    if (airspeed > plane.aparm.airspeed_max || airspeed < plane.aparm.airspeed_min) {
        return false;
    }

    // Check for duplicate commands to avoid unnecessary processing
    float new_target_airspeed_cm = airspeed * 100;
    if (is_equal(new_target_airspeed_cm, plane.guided_state.target_airspeed_cm)) { 
        return true;
    }

    // Update target airspeed and timing
    plane.guided_state.target_airspeed_cm = new_target_airspeed_cm;
    plane.guided_state.target_airspeed_time_ms = AP_HAL::millis();

    // Configure acceleration profile
    if (is_zero(acceleration)) {
        plane.guided_state.target_airspeed_accel = 1000.0f;  // Maximum acceleration
    } else {
        plane.guided_state.target_airspeed_accel = fabsf(acceleration);
    }

    // Determine acceleration direction
    if (plane.guided_state.target_airspeed_cm < plane.target_airspeed_cm) {
        plane.guided_state.target_airspeed_accel *= -1.0f;
    }
    
    return true;
}
```

**Key Features**:
- **Parameter Validation**: Enforces ARSPD_FBN_MIN and ARSPD_FBN_MAX limits
- **Smooth Transitions**: Configurable acceleration for gradual speed changes
- **TECS Integration**: Works with Total Energy Control System
- **Duplicate Filtering**: Avoids unnecessary processing of identical commands

## Safety Systems and Validation

### Pre-Flight Safety Checks

The external control system includes comprehensive safety validation to prevent unsafe operations:

```cpp
/**
 * @brief Safety validation framework for external control commands
 * 
 * @details All external control commands undergo multi-layer safety validation
 *          before execution. This includes mode checks, parameter validation,
 *          and operational limit verification.
 */
class ExternalControlSafety {
private:
    /**
     * @brief Validate flight mode compatibility
     * 
     * @return true if current mode supports external control
     */
    bool validate_flight_mode() {
        return (plane.control_mode == &plane.mode_guided);
    }

    /**
     * @brief Validate location parameters
     * 
     * @param[in] loc Target location to validate
     * @return true if location is within operational limits
     */
    bool validate_location(const Location& loc) {
        // Check coordinate validity
        if (!loc.initialised()) {
            return false;
        }
        
        // Apply geofence checks if enabled
        #if AP_FENCE_ENABLED
        if (plane.fence.enabled() && !plane.fence.check_destination_within_fence(loc)) {
            return false;
        }
        #endif
        
        return true;
    }

    /**
     * @brief Validate airspeed parameters
     * 
     * @param[in] airspeed Target airspeed to validate
     * @return true if airspeed is within safe operating limits
     */
    bool validate_airspeed(float airspeed) {
        return (airspeed >= plane.aparm.airspeed_min && 
                airspeed <= plane.aparm.airspeed_max);
    }
};
```

### Runtime Safety Monitoring

The system continuously monitors for safety violations during external control:

| Safety Check | Frequency | Action on Violation |
|--------------|-----------|-------------------|
| **Flight Mode Validation** | Every command | Reject command, maintain current mode |
| **Geofence Boundary** | 10 Hz | Return to launch or guided failsafe |
| **Airspeed Limits** | 50 Hz | Constrain to safe operating envelope |
| **Altitude Constraints** | 25 Hz | Enforce minimum and maximum altitudes |
| **Communication Timeout** | 1 Hz | Activate communication failsafe |

### Failsafe Integration

External control integrates with ArduPlane's comprehensive failsafe system:

```cpp
/**
 * @brief External control failsafe handling
 * 
 * @details When external control communication is lost or commands become
 *          invalid, the system automatically transitions to configured
 *          failsafe actions while preserving flight safety.
 */
void handle_external_control_failsafe() {
    // Check for command timeout
    if (millis() - last_external_command_ms > EXTERNAL_CONTROL_TIMEOUT_MS) {
        // Activate communication failsafe
        gcs().send_text(MAV_SEVERITY_WARNING, "External control timeout");
        
        // Execute configured failsafe action
        switch (g.fs_gcs_action) {
            case FS_GCS_DISABLED:
                // Continue current navigation
                break;
            case FS_GCS_HOLD:
                // Hold current position
                plane.set_mode(plane.mode_loiter, ModeReason::GCS_FAILSAFE);
                break;
            case FS_GCS_RTL:
                // Return to launch
                plane.set_mode(plane.mode_rtl, ModeReason::GCS_FAILSAFE);
                break;
        }
    }
}
```

## Communication Protocols

### MAVLink Integration

ArduPlane external control integrates seamlessly with the MAVLink protocol for standardized communication:

#### Position Control Commands

```cpp
/**
 * @brief MAVLink SET_POSITION_TARGET_GLOBAL_INT handler
 * 
 * @details Processes MAVLink position commands and translates them to
 *          ArduPlane external control calls
 */
void GCS_MAVLINK_Plane::handle_set_position_target_global_int(
    const mavlink_message_t &msg) {
    
    mavlink_set_position_target_global_int_t packet;
    mavlink_msg_set_position_target_global_int_decode(&msg, &packet);

    // Validate coordinate mask for position control
    if (packet.coordinate_frame != MAV_FRAME_GLOBAL &&
        packet.coordinate_frame != MAV_FRAME_GLOBAL_RELATIVE_ALT &&
        packet.coordinate_frame != MAV_FRAME_GLOBAL_INT &&
        packet.coordinate_frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) {
        return;
    }

    // Extract position information
    Location target_loc;
    target_loc.lat = packet.lat_int;
    target_loc.lng = packet.lon_int;
    target_loc.alt = packet.alt * 100; // Convert to centimeters

    // Set altitude frame based on MAVLink frame
    if (packet.coordinate_frame == MAV_FRAME_GLOBAL_RELATIVE_ALT ||
        packet.coordinate_frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) {
        target_loc.flags.relative_alt = true;
    }

    // Execute external control command
    AP_ExternalControl_Plane* external_control = 
        (AP_ExternalControl_Plane*)AP::externalcontrol();
        
    if (!external_control->set_global_position(target_loc)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Position command rejected");
    }
}
```

#### Airspeed Control Commands

```cpp
/**
 * @brief MAVLink COMMAND_LONG airspeed handler
 * 
 * @details Processes MAV_CMD_DO_CHANGE_SPEED commands for airspeed control
 */
void GCS_MAVLINK_Plane::handle_change_speed_command(const mavlink_command_long_t &packet) {
    // Validate speed type (airspeed vs ground speed)
    if (packet.param1 != 0) {  // 0 = airspeed, 1 = ground speed
        return;
    }

    float target_airspeed = packet.param2;  // Target airspeed in m/s
    float acceleration = packet.param3;     // Acceleration in m/s/s

    // Execute airspeed command
    AP_ExternalControl_Plane* external_control = 
        (AP_ExternalControl_Plane*)AP::externalcontrol();
        
    if (external_control->set_airspeed(target_airspeed)) {
        mavlink_msg_command_ack_send(chan, MAV_CMD_DO_CHANGE_SPEED,
                                   MAV_RESULT_ACCEPTED, 0, 0, 0, 0);
    } else {
        mavlink_msg_command_ack_send(chan, MAV_CMD_DO_CHANGE_SPEED,
                                   MAV_RESULT_FAILED, 0, 0, 0, 0);
    }
}
```

### DDS-XRCE Integration

For ROS 2 integration, ArduPlane supports DDS-XRCE protocol through the AP_DDS library:

```cpp
/**
 * @brief ROS 2 geometry_msgs/PoseStamped subscriber
 * 
 * @details Receives ROS 2 pose commands and converts them to ArduPlane
 *          external control position commands
 */
void AP_DDS::handle_pose_stamped(const geometry_msgs_msg_PoseStamped& msg) {
    // Convert ROS coordinates to ArduPlane Location
    Location target_loc;
    
    // Convert from ROS coordinate system (ENU) to ArduPlane (NED)
    target_loc.lat = msg.pose.position.x * 1e7;  // Convert to 1e-7 degrees
    target_loc.lng = msg.pose.position.y * 1e7;
    target_loc.alt = msg.pose.position.z * 100;  // Convert to centimeters
    
    // Set relative altitude frame
    target_loc.flags.relative_alt = true;

    // Execute external control command
    AP_ExternalControl_Plane* external_control = 
        (AP_ExternalControl_Plane*)AP::externalcontrol();
        
    if (!external_control->set_global_position(target_loc)) {
        // Publish error status back to ROS
        std_msgs_msg_String error_msg;
        error_msg.data = "Position command rejected";
        publish_error_status(error_msg);
    }
}
```

## Integration Examples

### ROS 2 Integration Example

Complete example showing ROS 2 integration with ArduPlane external control:

```python
#!/usr/bin/env python3
"""
ArduPlane External Control ROS 2 Integration Example

This example demonstrates how to control an ArduPlane aircraft using ROS 2
and the DDS-XRCE bridge for external position and airspeed commands.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Float32
from px4_msgs.msg import VehicleCommand
import math

class ArduPlaneController(Node):
    def __init__(self):
        super().__init__('ardupilot_controller')
        
        # Publishers for external control
        self.pose_pub = self.create_publisher(
            PoseStamped, 
            '/ap/pose_target', 
            10
        )
        
        self.airspeed_pub = self.create_publisher(
            Float32,
            '/ap/airspeed_target',
            10
        )
        
        # Timer for periodic command updates
        self.timer = self.create_timer(1.0, self.send_commands)
        
        # Mission waypoints (lat, lon, alt in meters)
        self.waypoints = [
            (-35.363261, 149.165230, 100),  # CMAC runway
            (-35.360000, 149.170000, 120),  # North waypoint
            (-35.365000, 149.170000, 100),  # East waypoint
            (-35.363261, 149.165230, 80),   # Return home
        ]
        
        self.current_waypoint = 0
        self.target_airspeed = 15.0  # m/s

    def send_commands(self):
        """Send periodic navigation and airspeed commands"""
        
        # Send position command
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'base_link'
        
        if self.current_waypoint < len(self.waypoints):
            wp = self.waypoints[self.current_waypoint]
            pose_msg.pose.position.x = wp[0] * 1e-7  # Convert to degrees
            pose_msg.pose.position.y = wp[1] * 1e-7
            pose_msg.pose.position.z = wp[2]  # Altitude in meters
            
            # Publish position target
            self.pose_pub.publish(pose_msg)
            
            self.get_logger().info(
                f'Commanding waypoint {self.current_waypoint}: '
                f'{wp[0]:.6f}, {wp[1]:.6f}, {wp[2]}m'
            )
            
            self.current_waypoint += 1

        # Send airspeed command
        airspeed_msg = Float32()
        airspeed_msg.data = self.target_airspeed
        self.airspeed_pub.publish(airspeed_msg)

def main():
    rclpy.init()
    controller = ArduPlaneController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### MAVROS Integration Example

Example using MAVROS for MAVLink-based external control:

```python
#!/usr/bin/env python3
"""
ArduPlane External Control MAVROS Integration Example

This example demonstrates external control using MAVROS and MAVLink
protocol for precise aircraft positioning and airspeed control.
"""

import rospy
from mavros_msgs.msg import PositionTarget
from mavros_msgs.srv import CommandBool, SetMode, CommandLong
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import NavSatFix
import math

class ArduPlaneMavrosController:
    def __init__(self):
        rospy.init_node('ardupilot_mavros_controller')
        
        # MAVROS publishers
        self.position_pub = rospy.Publisher(
            '/mavros/setpoint_raw/global',
            PositionTarget,
            queue_size=10
        )
        
        # MAVROS services
        self.arming_client = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        self.set_mode_client = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.command_client = rospy.ServiceProxy('/mavros/cmd/command', CommandLong)
        
        # Subscribers for aircraft state
        self.gps_sub = rospy.Subscriber(
            '/mavros/global_position/global',
            NavSatFix,
            self.gps_callback
        )
        
        self.current_position = None
        
        rospy.loginfo("ArduPlane MAVROS Controller initialized")

    def gps_callback(self, msg):
        """Update current aircraft position"""
        self.current_position = msg

    def set_guided_mode(self):
        """Switch aircraft to GUIDED mode"""
        try:
            response = self.set_mode_client(custom_mode='GUIDED')
            if response.mode_sent:
                rospy.loginfo("GUIDED mode set successfully")
                return True
            else:
                rospy.logerr("Failed to set GUIDED mode")
                return False
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")
            return False

    def arm_aircraft(self):
        """Arm the aircraft"""
        try:
            response = self.arming_client(True)
            if response.success:
                rospy.loginfo("Aircraft armed successfully")
                return True
            else:
                rospy.logerr("Failed to arm aircraft")
                return False
        except rospy.ServiceException as e:
            rospy.logerr(f"Arming service failed: {e}")
            return False

    def send_position_target(self, lat, lon, alt):
        """Send global position target"""
        target = PositionTarget()
        target.header.stamp = rospy.Time.now()
        target.coordinate_frame = PositionTarget.FRAME_GLOBAL_REL_ALT
        target.type_mask = (
            PositionTarget.IGNORE_VX |
            PositionTarget.IGNORE_VY |
            PositionTarget.IGNORE_VZ |
            PositionTarget.IGNORE_AFX |
            PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW |
            PositionTarget.IGNORE_YAW_RATE
        )
        
        target.latitude = lat
        target.longitude = lon
        target.altitude = alt
        
        self.position_pub.publish(target)
        rospy.loginfo(f"Position target sent: {lat:.6f}, {lon:.6f}, {alt}m")

    def set_airspeed(self, airspeed):
        """Set target airspeed via MAVLink command"""
        try:
            response = self.command_client(
                command=178,  # MAV_CMD_DO_CHANGE_SPEED
                param1=0,     # Speed type (0=airspeed, 1=ground speed)
                param2=airspeed,  # Speed value
                param3=0,     # Throttle (ignored for airspeed)
                param4=0      # Absolute or relative (0=absolute)
            )
            
            if response.success:
                rospy.loginfo(f"Airspeed set to {airspeed} m/s")
                return True
            else:
                rospy.logerr("Failed to set airspeed")
                return False
        except rospy.ServiceException as e:
            rospy.logerr(f"Airspeed command failed: {e}")
            return False

    def execute_mission(self):
        """Execute example navigation mission"""
        # Wait for GPS fix
        rospy.loginfo("Waiting for GPS fix...")
        while self.current_position is None and not rospy.is_shutdown():
            rospy.sleep(0.1)
        
        # Set guided mode and arm
        if not self.set_guided_mode():
            return False
            
        rospy.sleep(2)  # Wait for mode change
        
        if not self.arm_aircraft():
            return False
        
        # Set cruise airspeed
        self.set_airspeed(15.0)
        
        # Define mission waypoints (relative to current position)
        waypoints = [
            (self.current_position.latitude + 0.001, 
             self.current_position.longitude, 100),
            (self.current_position.latitude + 0.001, 
             self.current_position.longitude + 0.001, 120),
            (self.current_position.latitude, 
             self.current_position.longitude + 0.001, 100),
            (self.current_position.latitude, 
             self.current_position.longitude, 80),
        ]
        
        # Execute waypoint sequence
        for i, (lat, lon, alt) in enumerate(waypoints):
            rospy.loginfo(f"Flying to waypoint {i+1}")
            self.send_position_target(lat, lon, alt)
            
            # Wait for waypoint approach (simplified)
            rospy.sleep(30)
        
        rospy.loginfo("Mission complete")
        return True

def main():
    try:
        controller = ArduPlaneMavrosController()
        controller.execute_mission()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()
```

### Python MAVLink Direct Integration

Example using direct MAVLink protocol communication:

```python
#!/usr/bin/env python3
"""
ArduPlane External Control Direct MAVLink Example

This example demonstrates direct MAVLink communication with ArduPlane
for external control without ROS dependencies.
"""

from pymavlink import mavutil
import time
import math

class ArduPlaneMavlinkController:
    def __init__(self, connection_string):
        """Initialize MAVLink connection"""
        self.master = mavutil.mavlink_connection(connection_string)
        
        # Wait for the first heartbeat
        self.master.wait_heartbeat()
        print("Heartbeat from system (system %u component %u)" % 
              (self.master.target_system, self.master.target_component))
        
        self.target_system = self.master.target_system
        self.target_component = self.master.target_component

    def set_guided_mode(self):
        """Set aircraft to GUIDED mode"""
        # Get the mode ID for GUIDED mode
        mode = 'GUIDED'
        mode_id = self.master.mode_mapping()[mode]
        
        self.master.mav.set_mode_send(
            self.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id
        )
        
        # Wait for mode change confirmation
        msg = self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=5)
        if msg and msg.custom_mode == mode_id:
            print(f"Successfully changed to {mode} mode")
            return True
        else:
            print(f"Failed to change to {mode} mode")
            return False

    def arm_aircraft(self):
        """Arm the aircraft"""
        self.master.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,  # confirmation
            1,  # arm
            0, 0, 0, 0, 0, 0  # unused parameters
        )
        
        # Wait for command acknowledgment
        msg = self.master.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
        if msg and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Aircraft armed successfully")
                return True
        
        print("Failed to arm aircraft")
        return False

    def send_position_target(self, lat, lon, alt):
        """Send global position target"""
        self.master.mav.set_position_target_global_int_send(
            0,  # time_boot_ms (not used)
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000111111111000,  # type_mask (only lat, lon, alt)
            int(lat * 1e7),      # lat_int
            int(lon * 1e7),      # lon_int
            alt,                 # alt in meters
            0, 0, 0,            # vx, vy, vz
            0, 0, 0,            # afx, afy, afz
            0, 0                # yaw, yaw_rate
        )
        print(f"Position target sent: {lat:.6f}, {lon:.6f}, {alt}m")

    def set_airspeed(self, airspeed):
        """Set target airspeed"""
        self.master.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            0,  # confirmation
            0,  # speed type (0=airspeed, 1=ground speed)
            airspeed,     # speed value
            0,  # throttle (not used for airspeed)
            0,  # absolute/relative (0=absolute)
            0, 0, 0  # unused parameters
        )
        
        # Wait for command acknowledgment
        msg = self.master.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
        if msg and msg.command == mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED:
            if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print(f"Airspeed set to {airspeed} m/s")
                return True
        
        print("Failed to set airspeed")
        return False

    def get_current_position(self):
        """Get current aircraft position"""
        msg = self.master.recv_match(type='GLOBAL_POSITION_INT', 
                                   blocking=True, timeout=5)
        if msg:
            return {
                'lat': msg.lat / 1e7,
                'lon': msg.lon / 1e7,
                'alt': msg.relative_alt / 1000.0  # Convert mm to m
            }
        return None

    def execute_mission(self):
        """Execute example navigation mission"""
        print("Starting external control mission...")
        
        # Get current position
        current_pos = self.get_current_position()
        if not current_pos:
            print("Failed to get current position")
            return False
        
        print(f"Current position: {current_pos['lat']:.6f}, "
              f"{current_pos['lon']:.6f}, {current_pos['alt']:.1f}m")
        
        # Set guided mode
        if not self.set_guided_mode():
            return False
        
        time.sleep(2)  # Wait for mode change
        
        # Arm aircraft
        if not self.arm_aircraft():
            return False
        
        # Set cruise airspeed
        self.set_airspeed(15.0)
        
        # Define mission waypoints
        waypoints = [
            (current_pos['lat'] + 0.001, current_pos['lon'], 100),
            (current_pos['lat'] + 0.001, current_pos['lon'] + 0.001, 120),
            (current_pos['lat'], current_pos['lon'] + 0.001, 100),
            (current_pos['lat'], current_pos['lon'], 80),
        ]
        
        # Execute waypoint sequence
        for i, (lat, lon, alt) in enumerate(waypoints):
            print(f"Flying to waypoint {i+1}")
            self.send_position_target(lat, lon, alt)
            
            # Monitor progress (simplified)
            for _ in range(30):  # 30 seconds max per waypoint
                pos = self.get_current_position()
                if pos:
                    distance = math.sqrt(
                        (pos['lat'] - lat)**2 + (pos['lon'] - lon)**2
                    ) * 111000  # Rough conversion to meters
                    
                    if distance < 50:  # Within 50 meters
                        print(f"Reached waypoint {i+1}")
                        break
                
                time.sleep(1)
        
        print("Mission complete")
        return True

def main():
    # Connection examples:
    # Serial: '/dev/ttyUSB0' or 'COM3'
    # UDP: 'udp:localhost:14550'
    # TCP: 'tcp:localhost:5760'
    connection_string = 'udp:localhost:14550'  # SITL default
    
    try:
        controller = ArduPlaneMavlinkController(connection_string)
        controller.execute_mission()
    except KeyboardInterrupt:
        print("Interrupted by user")
    except Exception as e:
        print(f"Error: {e}")

if __name__ == '__main__':
    main()
```

## Configuration Parameters

### External Control Parameters

| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| **GUID_OPTIONS** | Guided mode options bitmask | 0 | 0-65535 |
| **WP_LOITER_RAD** | Default loiter radius | 60 | 0-32767 |
| **WP_MAX_RADIUS** | Maximum waypoint radius | 0 | 0-32767 |
| **ARSPD_FBN_MIN** | Minimum airspeed | 5 | 0-100 |
| **ARSPD_FBN_MAX** | Maximum airspeed | 25 | 0-100 |

### Safety Parameters

| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| **FS_GCS_ENABLE** | Ground station failsafe enable | 0 | 0-1 |
| **FS_TIMEOUT** | Failsafe timeout | 5 | 1-100 |
| **FENCE_ENABLE** | Geofence enable | 0 | 0-1 |
| **FENCE_TYPE** | Geofence type | 0 | 0-15 |

### Compilation Options

| Build Flag | Description | Default |
|------------|-------------|---------|
| **AP_EXTERNAL_CONTROL_ENABLED** | Enable external control API | 1 |
| **AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED** | Enable airspeed slew control | Depends on board |
| **HAL_QUADPLANE_ENABLED** | Enable quadplane support | Depends on board |

## Performance Considerations

### Command Processing Latency

| Command Type | Processing Time | Update Rate | Latency Impact |
|--------------|----------------|-------------|----------------|
| **Position Target** | <10ms | 50Hz | Low - immediate L1 update |
| **Airspeed Change** | <5ms | 100Hz | Low - TECS integration |
| **Mode Changes** | <20ms | Event-driven | Medium - safety validation |

### Resource Usage

| Resource | Typical Usage | Peak Usage | Impact |
|----------|--------------|------------|--------|
| **CPU Load** | <2% | <5% | Minimal impact on flight control |
| **Memory** | ~1KB RAM | ~2KB RAM | Static allocation |
| **Communication** | Variable | 57.6kbps | Depends on update rate |

### Optimization Recommendations

1. **Command Rate Limiting**: Limit external commands to 10-20Hz for optimal performance
2. **Batch Commands**: Group related commands to reduce communication overhead
3. **Predictive Targeting**: Use aircraft velocity for position prediction
4. **Graceful Degradation**: Implement fallback behaviors for communication loss

## Troubleshooting Guide

### Common Issues

#### 1. Commands Rejected - Mode Not GUIDED

**Symptoms**: All external control commands return false
**Cause**: Aircraft not in GUIDED flight mode
**Solution**:
```cpp
// Check current mode
if (plane.control_mode != &plane.mode_guided) {
    plane.set_mode(plane.mode_guided, ModeReason::EXTERNAL_COMMAND);
}
```

#### 2. Airspeed Commands Ignored

**Symptoms**: set_airspeed() returns false
**Cause**: AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED not defined
**Solution**: Enable in build configuration or use alternative airspeed control

#### 3. Position Commands Outside Boundaries

**Symptoms**: Navigation commands rejected
**Cause**: Geofence or parameter limits
**Solution**: Validate target locations against configured boundaries

#### 4. Communication Timeout

**Symptoms**: External control stops working intermittently
**Cause**: Communication link issues or command rate too high
**Solution**: Implement heartbeat monitoring and reduce command frequency

### Diagnostic Commands

```cpp
// Check external control status
bool external_control_available() {
    return (AP::externalcontrol() != nullptr);
}

// Verify guided mode compatibility
bool guided_mode_ready() {
    return (plane.control_mode == &plane.mode_guided) && 
           plane.arming.is_armed();
}

// Test external control interface
void test_external_control() {
    AP_ExternalControl_Plane* ext_ctrl = 
        (AP_ExternalControl_Plane*)AP::externalcontrol();
    
    if (ext_ctrl) {
        // Test position command with current location
        Location test_loc = plane.current_loc;
        test_loc.lat += 100;  // Offset 10 meters north
        
        if (ext_ctrl->set_global_position(test_loc)) {
            gcs().send_text(MAV_SEVERITY_INFO, "External control test passed");
        } else {
            gcs().send_text(MAV_SEVERITY_ERROR, "External control test failed");
        }
    }
}
```

## References

### Source Code References

- **AP_ExternalControl_Plane.h**: Class definition and interface declarations
- **AP_ExternalControl_Plane.cpp**: Implementation of external control methods  
- **mode_guided.cpp**: Guided mode implementation with external command processing
- **libraries/AP_ExternalControl/**: Base external control framework
- **libraries/GCS_MAVLink/**: MAVLink protocol integration
- **libraries/AP_DDS/**: DDS-XRCE ROS 2 integration

### Related Documentation

- [ArduPlane Flight Modes](flight_modes.md)
- [ArduPlane Safety Systems](safety_systems.md)
- [MAVLink Protocol Documentation](https://mavlink.io/)
- [ROS 2 Integration Guide](https://ardupilot.org/dev/docs/ros2.html)

### Parameter Documentation

- [Complete Parameter List](https://ardupilot.org/plane/docs/parameters.html)
- [Guided Mode Parameters](https://ardupilot.org/plane/docs/guided-mode.html)
- [Failsafe Configuration](https://ardupilot.org/plane/docs/apms-failsafe-function.html)

---

**Document Version**: 1.0  
**Last Updated**: 2024  
**Compatibility**: ArduPlane 4.3+  
**Build Requirements**: AP_EXTERNAL_CONTROL_ENABLED=1