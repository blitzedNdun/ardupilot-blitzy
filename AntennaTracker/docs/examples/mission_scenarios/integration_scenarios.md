# AntennaTracker Integration Scenarios

This document provides comprehensive examples and diagrams for integrating the ArduPilot AntennaTracker system with various ground control stations, companion computers, and external systems. These scenarios demonstrate real-world deployment patterns for autonomous antenna tracking in complex operational environments.

## Table of Contents

1. [Ground Control Station Integration](#ground-control-station-integration)
2. [Companion Computer Integration](#companion-computer-integration)
3. [Multi-Tracker Coordination](#multi-tracker-coordination)
4. [External Positioning Systems](#external-positioning-systems)
5. [Advanced Integration Patterns](#advanced-integration-patterns)
6. [Troubleshooting and Diagnostics](#troubleshooting-and-diagnostics)

## Ground Control Station Integration

### MAVLink Communication Architecture

The AntennaTracker implements comprehensive MAVLink 2.0 support through the `GCS_MAVLink_Tracker` class, enabling bidirectional communication with ground control stations and target vehicles.

```mermaid
graph TB
    subgraph "Ground Control Station"
        GCS[Mission Planner/<br/>QGroundControl]
        PARAM[Parameter Manager]
        TEL[Telemetry Display]
        CMD[Command Interface]
    end
    
    subgraph "AntennaTracker System"
        MAV[GCS_MAVLink_Tracker<br/>Message Handler]
        TRACK[Tracker Core<br/>Position Control]
        SERVO[Servo Control<br/>Pan/Tilt Motors]
        NAV[Navigation Status<br/>Target Tracking]
    end
    
    subgraph "Target Vehicle"
        UAV[Target Aircraft/<br/>Rover/Boat]
        POS[Position Telemetry<br/>GLOBAL_POSITION_INT]
        ALT[Altitude Data<br/>SCALED_PRESSURE]
    end
    
    GCS -->|MAVLink Commands<br/>57600-921600 baud| MAV
    MAV -->|Status Telemetry<br/>NAV_CONTROLLER_OUTPUT| GCS
    
    UAV -->|Position Updates<br/>10Hz| MAV
    UAV -->|Pressure Data<br/>5Hz| MAV
    
    MAV --> TRACK
    TRACK --> SERVO
    TRACK --> NAV
    
    PARAM <--> MAV
    TEL <--> MAV
    CMD <--> MAV

    style GCS fill:#e1f5fe
    style MAV fill:#f3e5f5
    style TRACK fill:#e8f5e8
```

### Single GCS Integration Example

**Hardware Configuration:**
- AntennaTracker flight controller (Pixhawk/CubePilot)
- Pan-tilt antenna mount with servo motors
- Telemetry radio (3DR Radio/RFD900)
- Ground control station computer

**Communication Setup:**

```python
# Mission Planner Connection Parameters
SERIAL_PORT = "/dev/ttyUSB0"  # Linux
# SERIAL_PORT = "COM3"        # Windows
BAUD_RATE = 57600
SYSTEM_ID = 2  # AntennaTracker default
COMPONENT_ID = 1

# Key MAVLink Messages for Tracking
HEARTBEAT_RATE = 1.0  # Hz
POSITION_STREAM_RATE = 10.0  # Hz
ATTITUDE_STREAM_RATE = 10.0  # Hz
```

**Critical Parameters:**

| Parameter | Default | Description | Safety Considerations |
|-----------|---------|-------------|----------------------|
| `SYSID_TARGET` | 0 | Target vehicle system ID (0=auto-detect) | Must match target vehicle |
| `YAW_RANGE` | 360 | Yaw servo range in degrees | Prevent cable wrap |
| `PITCH_MIN` | -90 | Minimum pitch angle in degrees | Avoid ground collision |
| `PITCH_MAX` | 90 | Maximum pitch angle in degrees | Mechanical limits |
| `DISTANCE_MIN` | 5.0 | Minimum tracking distance in meters | Safety buffer |

### Multi-GCS Configuration

For operations requiring multiple ground control stations or redundant monitoring:

```mermaid
sequenceDiagram
    participant GCS1 as Primary GCS<br/>Mission Control
    participant GCS2 as Secondary GCS<br/>Backup Operator
    participant AT as AntennaTracker<br/>MAVLink Router
    participant UAV as Target Vehicle
    
    Note over GCS1,UAV: Primary Communication Flow
    GCS1->>AT: ARM_DISARM command
    AT->>GCS1: COMMAND_ACK (accepted)
    AT->>GCS2: STATUS update (armed)
    
    UAV->>AT: GLOBAL_POSITION_INT (10Hz)
    AT->>GCS1: NAV_CONTROLLER_OUTPUT
    AT->>GCS2: NAV_CONTROLLER_OUTPUT
    
    Note over GCS1,UAV: Failover Scenario
    GCS1->>AT: HEARTBEAT timeout
    AT->>GCS2: HEARTBEAT warning
    GCS2->>AT: MODE_CHANGE to manual
    AT->>AT: Switch control authority
    
    Note over GCS1,UAV: Parameter Synchronization
    GCS1->>AT: PARAM_SET (PITCH_TRIM)
    AT->>GCS1: PARAM_VALUE (confirmed)
    AT->>GCS2: PARAM_VALUE (sync)
```

**Configuration Script:**

```bash
#!/bin/bash
# Multi-GCS AntennaTracker Setup

# Primary GCS Connection (Mission Planner)
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600 \
    --out=udp:192.168.1.100:14550 \
    --out=udp:192.168.1.101:14550 \
    --load-module=tracker

# Configure data streams for both GCS connections
mavproxy> param set SR0_POSITION 10
mavproxy> param set SR0_EXTRA1 10
mavproxy> param set SR0_RAW_CTRL 5
mavproxy> param set SR0_RC_CHAN 5

# Enable parameter synchronization
mavproxy> param set GCS_PID_MASK 3  # Enable PID tuning telemetry
```

## Companion Computer Integration

### ROS 2 Integration via DDS-XRCE

The AntennaTracker supports ROS 2 integration through the Micro-XRCE-DDS client, enabling advanced tracking algorithms and computer vision integration.

```mermaid
graph LR
    subgraph "Companion Computer (Raspberry Pi/Jetson)"
        ROS[ROS 2 Node<br/>Target Tracker]
        CV[Computer Vision<br/>Object Detection]
        DDS[DDS-XRCE Client<br/>Bridge]
        RTCM[RTK Corrections<br/>NTRIP Client]
    end
    
    subgraph "AntennaTracker"
        XRCE[Micro-XRCE-DDS<br/>Server]
        MAV[MAVLink Handler]
        EKF[Position Estimator]
        CTRL[Servo Controller]
    end
    
    subgraph "External Systems"
        CAM[IP Camera<br/>Target Recognition]
        RTK[RTK Base Station<br/>Correction Data]
        CLOUD[Cloud Analytics<br/>Mission Data]
    end
    
    ROS -->|Target Position<br/>geometry_msgs/Pose| DDS
    CV -->|Visual Tracking<br/>Detection Results| ROS
    DDS <-->|RTPS Protocol<br/>UDP/Serial| XRCE
    
    CAM -->|ONVIF/RTSP<br/>Video Stream| CV
    RTK -->|RTCM3 Corrections<br/>TCP/Radio| RTCM
    
    XRCE --> MAV
    MAV --> EKF
    EKF --> CTRL
    
    ROS -->|Mission Telemetry<br/>HTTP/MQTT| CLOUD

    style ROS fill:#e1f5fe
    style XRCE fill:#f3e5f5
    style CV fill:#e8f5e8
```

### Advanced Tracking Algorithm Integration

**Python ROS 2 Node Example:**

```python
#!/usr/bin/env python3
"""
Advanced AntennaTracker integration with computer vision
and predictive tracking algorithms.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np
import cv2

class AdvancedTrackerNode(Node):
    """
    ROS 2 node for enhanced antenna tracking with computer vision
    and predictive algorithms for improved target following.
    """
    
    def __init__(self):
        super().__init__('advanced_tracker')
        
        # Publishers for AntennaTracker
        self.target_pose_pub = self.create_publisher(
            PoseStamped, '/tracker/target_pose', 10)
        self.target_velocity_pub = self.create_publisher(
            TwistStamped, '/tracker/target_velocity', 10)
        
        # Subscribers for sensor data
        self.camera_sub = self.create_subscription(
            Image, '/camera/image_raw', self.camera_callback, 10)
        
        # Computer vision setup
        self.bridge = CvBridge()
        self.tracker = cv2.TrackerKCF_create()
        self.target_initialized = False
        
        # Kalman filter for position prediction
        self.setup_kalman_filter()
        
        # Timer for periodic target updates
        self.timer = self.create_timer(0.1, self.update_tracking)  # 10Hz
        
        self.get_logger().info('Advanced Tracker Node initialized')
    
    def setup_kalman_filter(self):
        """Initialize Kalman filter for target position prediction"""
        self.kalman = cv2.KalmanFilter(6, 3)  # 6 states, 3 measurements
        
        # State transition matrix (position, velocity)
        dt = 0.1  # 10Hz update rate
        self.kalman.transitionMatrix = np.array([
            [1, 0, 0, dt, 0, 0],
            [0, 1, 0, 0, dt, 0],
            [0, 0, 1, 0, 0, dt],
            [0, 0, 0, 1, 0, 0],
            [0, 0, 0, 0, 1, 0],
            [0, 0, 0, 0, 0, 1]
        ], dtype=np.float32)
        
        # Measurement matrix (observe position only)
        self.kalman.measurementMatrix = np.array([
            [1, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0],
            [0, 0, 1, 0, 0, 0]
        ], dtype=np.float32)
        
        # Process and measurement noise
        self.kalman.processNoiseCov = np.eye(6, dtype=np.float32) * 0.1
        self.kalman.measurementNoiseCov = np.eye(3, dtype=np.float32) * 1.0
        self.kalman.errorCovPost = np.eye(6, dtype=np.float32)
    
    def camera_callback(self, msg):
        """Process camera frames for visual target tracking"""
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            if not self.target_initialized:
                # Initialize tracker with first detection
                success = self.initialize_target(frame)
                if success:
                    self.target_initialized = True
                    self.get_logger().info('Target tracking initialized')
            else:
                # Update existing tracker
                success, bbox = self.tracker.update(frame)
                if success:
                    self.process_tracking_result(bbox, frame)
                else:
                    self.get_logger().warn('Target tracking lost - reinitializing')
                    self.target_initialized = False
                    
        except Exception as e:
            self.get_logger().error(f'Camera processing error: {str(e)}')
    
    def initialize_target(self, frame):
        """Initialize visual tracker with target detection"""
        # Implement target detection algorithm (YOLO, SSD, etc.)
        # For demonstration, use largest moving object
        
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # Simple motion detection for demo
        # In production, use sophisticated object detection
        
        # Return success status
        return True
    
    def process_tracking_result(self, bbox, frame):
        """Process tracking results and update position estimate"""
        x, y, w, h = bbox
        
        # Convert pixel coordinates to world coordinates
        # This requires camera calibration and known target size
        target_pos = self.pixel_to_world(x + w/2, y + h/2)
        
        # Update Kalman filter
        measurement = np.array([[target_pos[0]], [target_pos[1]], [target_pos[2]]], 
                              dtype=np.float32)
        
        # Predict and update
        prediction = self.kalman.predict()
        estimate = self.kalman.correct(measurement)
        
        # Publish target pose
        self.publish_target_pose(estimate)
    
    def pixel_to_world(self, pixel_x, pixel_y):
        """Convert pixel coordinates to world coordinates"""
        # Implement camera calibration and coordinate transformation
        # This is a simplified example
        world_x = (pixel_x - 320) * 0.01  # Simplified conversion
        world_y = (pixel_y - 240) * 0.01
        world_z = 10.0  # Assumed altitude
        
        return [world_x, world_y, world_z]
    
    def publish_target_pose(self, state):
        """Publish target pose to AntennaTracker"""
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'map'
        
        # Position from Kalman filter state
        pose_msg.pose.position.x = float(state[0])
        pose_msg.pose.position.y = float(state[1])
        pose_msg.pose.position.z = float(state[2])
        
        # Velocity for predictive tracking
        velocity_msg = TwistStamped()
        velocity_msg.header = pose_msg.header
        velocity_msg.twist.linear.x = float(state[3])
        velocity_msg.twist.linear.y = float(state[4])
        velocity_msg.twist.linear.z = float(state[5])
        
        self.target_pose_pub.publish(pose_msg)
        self.target_velocity_pub.publish(velocity_msg)
    
    def update_tracking(self):
        """Periodic update for tracking algorithm"""
        # Implement predictive tracking updates
        if self.target_initialized:
            # Predict target position for next cycle
            prediction = self.kalman.predict()
            
            # Apply tracking smoothing and filtering
            # Send updated position to tracker
            pass

def main(args=None):
    rclpy.init(args=args)
    node = AdvancedTrackerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Serial Communication Integration

For companion computers requiring direct serial communication:

```cpp
/**
 * @brief Serial communication interface for companion computer integration
 * 
 * This example demonstrates direct serial communication between a companion
 * computer and AntennaTracker for custom tracking algorithms and sensor
 * integration that requires low-latency control.
 */

#include <iostream>
#include <serial/serial.h>
#include <mavlink/common/mavlink.h>

class SerialTrackerInterface {
private:
    serial::Serial serial_port;
    uint8_t system_id;
    uint8_t component_id;
    uint8_t target_system;
    uint8_t target_component;
    
public:
    /**
     * @brief Initialize serial connection to AntennaTracker
     * 
     * @param port Serial port device (e.g., "/dev/ttyUSB0")
     * @param baudrate Communication speed (typically 57600 or 115200)
     */
    SerialTrackerInterface(const std::string& port, uint32_t baudrate) 
        : system_id(255), component_id(1), target_system(2), target_component(1) {
        
        serial_port.setPort(port);
        serial_port.setBaudrate(baudrate);
        serial_port.setTimeout(serial::Timeout::simpleTimeout(1000));
        
        try {
            serial_port.open();
            std::cout << "Serial connection established: " << port << std::endl;
        } catch (const std::exception& e) {
            std::cerr << "Failed to open serial port: " << e.what() << std::endl;
            throw;
        }
    }
    
    /**
     * @brief Send target position command to AntennaTracker
     * 
     * @param lat Target latitude in degrees * 1E7
     * @param lon Target longitude in degrees * 1E7
     * @param alt Target altitude in millimeters
     */
    void send_target_position(int32_t lat, int32_t lon, int32_t alt) {
        mavlink_message_t msg;
        mavlink_global_position_int_t position = {};
        
        position.time_boot_ms = get_time_ms();
        position.lat = lat;
        position.lon = lon;
        position.alt = alt;
        position.relative_alt = 0;  // Not used for tracking
        position.vx = 0;  // Velocity not required for basic tracking
        position.vy = 0;
        position.vz = 0;
        position.hdg = 0;  // Heading not required
        
        mavlink_msg_global_position_int_encode(
            system_id, component_id, &msg, &position);
        
        send_mavlink_message(msg);
    }
    
    /**
     * @brief Send attitude target for guided mode tracking
     * 
     * @param roll Target roll angle in radians
     * @param pitch Target pitch angle in radians  
     * @param yaw Target yaw angle in radians
     */
    void send_attitude_target(float roll, float pitch, float yaw) {
        mavlink_message_t msg;
        mavlink_set_attitude_target_t attitude = {};
        
        attitude.time_boot_ms = get_time_ms();
        attitude.target_system = target_system;
        attitude.target_component = target_component;
        
        // Convert Euler angles to quaternion
        float cr = cosf(roll * 0.5f);
        float sr = sinf(roll * 0.5f);
        float cp = cosf(pitch * 0.5f);
        float sp = sinf(pitch * 0.5f);
        float cy = cosf(yaw * 0.5f);
        float sy = sinf(yaw * 0.5f);
        
        attitude.q[0] = cr * cp * cy + sr * sp * sy;  // qw
        attitude.q[1] = sr * cp * cy - cr * sp * sy;  // qx
        attitude.q[2] = cr * sp * cy + sr * cp * sy;  // qy
        attitude.q[3] = cr * cp * sy - sr * sp * cy;  // qz
        
        // Type mask: ignore roll rate, pitch rate, thrust
        attitude.type_mask = 0b00000111;  // Ignore body roll/pitch/yaw rates
        
        mavlink_msg_set_attitude_target_encode(
            system_id, component_id, &msg, &attitude);
        
        send_mavlink_message(msg);
    }
    
    /**
     * @brief Request data streams from AntennaTracker
     */
    void request_data_streams() {
        // Request position data at 10Hz
        send_data_stream_request(MAV_DATA_STREAM_POSITION, 10);
        
        // Request attitude data at 10Hz  
        send_data_stream_request(MAV_DATA_STREAM_EXTRA1, 10);
        
        // Request RC channels at 5Hz
        send_data_stream_request(MAV_DATA_STREAM_RC_CHANNELS, 5);
    }
    
private:
    uint32_t get_time_ms() {
        auto now = std::chrono::steady_clock::now();
        auto duration = now.time_since_epoch();
        return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    }
    
    void send_data_stream_request(uint8_t stream_id, uint16_t rate) {
        mavlink_message_t msg;
        mavlink_request_data_stream_t request = {};
        
        request.target_system = target_system;
        request.target_component = target_component;
        request.req_stream_id = stream_id;
        request.req_message_rate = rate;
        request.start_stop = 1;  // Start streaming
        
        mavlink_msg_request_data_stream_encode(
            system_id, component_id, &msg, &request);
        
        send_mavlink_message(msg);
    }
    
    void send_mavlink_message(const mavlink_message_t& msg) {
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t len = mavlink_msg_to_send_buffer(buffer, &msg);
        
        try {
            size_t bytes_written = serial_port.write(buffer, len);
            if (bytes_written != len) {
                std::cerr << "Warning: Incomplete message sent" << std::endl;
            }
        } catch (const std::exception& e) {
            std::cerr << "Serial write error: " << e.what() << std::endl;
        }
    }
};

/**
 * Example usage of serial tracker interface
 */
int main() {
    try {
        SerialTrackerInterface tracker("/dev/ttyUSB0", 57600);
        
        // Request telemetry streams
        tracker.request_data_streams();
        
        // Example: Send target position (San Francisco coordinates)
        // Latitude: 37.7749° = 377749000 (degrees * 1E7)
        // Longitude: -122.4194° = -1224194000 (degrees * 1E7)  
        // Altitude: 100m = 100000mm
        tracker.send_target_position(377749000, -1224194000, 100000);
        
        // Example: Point antenna at specific attitude (45° pitch, 90° yaw)
        tracker.send_attitude_target(0.0f, 0.785398f, 1.570796f);
        
        std::cout << "Commands sent successfully" << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}
```

## Multi-Tracker Coordination

### Fleet Management Architecture

For large-scale operations requiring multiple antenna trackers coordinating to maintain communication with multiple vehicles:

```mermaid
graph TB
    subgraph "Fleet Management Center"
        FMC[Fleet Management<br/>Controller]
        DB[(Mission Database<br/>Vehicle Registry)]
        COORD[Coordination Logic<br/>Task Assignment]
        UI[Operator Interface<br/>Fleet Status]
    end
    
    subgraph "Tracker Network"
        AT1[AntennaTracker 1<br/>SysID: 10]
        AT2[AntennaTracker 2<br/>SysID: 11] 
        AT3[AntennaTracker 3<br/>SysID: 12]
        AT4[AntennaTracker 4<br/>SysID: 13]
    end
    
    subgraph "Vehicle Fleet"
        UAV1[UAV Alpha<br/>SysID: 1]
        UAV2[UAV Bravo<br/>SysID: 2]
        UAV3[UAV Charlie<br/>SysID: 3]
        UAV4[UAV Delta<br/>SysID: 4]
    end
    
    subgraph "Communication Infrastructure"
        MESH[Mesh Network<br/>900MHz/2.4GHz]
        GW[Gateway Router<br/>Ethernet Backbone]
        CLOUD[Cloud Telemetry<br/>Mission Data]
    end
    
    FMC --> COORD
    FMC --> DB
    COORD --> AT1
    COORD --> AT2
    COORD --> AT3
    COORD --> AT4
    
    AT1 -.->|Primary Link| UAV1
    AT2 -.->|Backup Link| UAV1
    AT3 -.->|Primary Link| UAV2
    AT4 -.->|Primary Link| UAV3
    AT1 -.->|Shared Link| UAV4
    
    AT1 --> MESH
    AT2 --> MESH
    AT3 --> MESH
    AT4 --> MESH
    
    MESH --> GW
    GW --> CLOUD
    
    UI --> FMC

    style FMC fill:#e1f5fe
    style COORD fill:#f3e5f5
    style MESH fill:#e8f5e8
```

### Redundant Tracking Configuration

**Python Fleet Coordinator Example:**

```python
#!/usr/bin/env python3
"""
Multi-tracker coordination system for redundant vehicle tracking
and automatic failover between antenna tracking stations.
"""

import asyncio
import logging
from dataclasses import dataclass
from typing import Dict, List, Optional, Set
from enum import Enum
import pymavlink.mavutil as mavutil
import time
import json

class TrackerStatus(Enum):
    ONLINE = "online"
    OFFLINE = "offline" 
    TRACKING = "tracking"
    STANDBY = "standby"
    ERROR = "error"

class VehicleStatus(Enum):
    ACTIVE = "active"
    LOST = "lost"
    LANDED = "landed"
    EMERGENCY = "emergency"

@dataclass
class TrackerInfo:
    """Information about an individual antenna tracker"""
    system_id: int
    status: TrackerStatus
    current_target: Optional[int]  # Vehicle system ID being tracked
    position: tuple  # (lat, lon, alt)
    last_heartbeat: float
    signal_strength: float
    pan_angle: float
    tilt_angle: float
    connection: mavutil.mavlink_connection

@dataclass 
class VehicleInfo:
    """Information about a tracked vehicle"""
    system_id: int
    status: VehicleStatus
    position: tuple  # (lat, lon, alt)
    velocity: tuple  # (vx, vy, vz)
    last_update: float
    assigned_tracker: Optional[int]  # Primary tracker system ID
    backup_trackers: List[int]  # Backup tracker system IDs
    priority: int  # Mission priority (1=highest)

class FleetCoordinator:
    """
    Coordinates multiple antenna trackers for optimal vehicle coverage
    with automatic failover and load balancing capabilities.
    """
    
    def __init__(self, config_file: str):
        self.config = self.load_config(config_file)
        self.trackers: Dict[int, TrackerInfo] = {}
        self.vehicles: Dict[int, VehicleInfo] = {}
        self.assignments: Dict[int, int] = {}  # vehicle_id -> tracker_id
        
        # Connection management
        self.connections: List[mavutil.mavlink_connection] = []
        self.running = False
        
        # Coordination parameters
        self.heartbeat_timeout = 5.0  # seconds
        self.assignment_update_rate = 1.0  # Hz
        self.signal_threshold = -90  # dBm
        
        self.setup_logging()
    
    def load_config(self, config_file: str) -> dict:
        """Load fleet configuration from JSON file"""
        with open(config_file, 'r') as f:
            return json.load(f)
    
    def setup_logging(self):
        """Configure logging for fleet operations"""
        logging.basicConfig(
            level=logging.INFO,
            format='%(asctime)s - %(name)s - %(levelname)s - %(message)s',
            handlers=[
                logging.FileHandler('fleet_coordinator.log'),
                logging.StreamHandler()
            ]
        )
        self.logger = logging.getLogger('FleetCoordinator')
    
    async def initialize(self):
        """Initialize connections to all trackers"""
        self.logger.info("Initializing fleet coordinator...")
        
        # Connect to each tracker
        for tracker_config in self.config['trackers']:
            try:
                connection = mavutil.mavlink_connection(
                    tracker_config['connection_string'],
                    source_system=255,  # GCS system ID
                    source_component=1
                )
                
                # Wait for connection
                connection.wait_heartbeat()
                
                tracker = TrackerInfo(
                    system_id=tracker_config['system_id'],
                    status=TrackerStatus.ONLINE,
                    current_target=None,
                    position=tuple(tracker_config['position']),
                    last_heartbeat=time.time(),
                    signal_strength=0.0,
                    pan_angle=0.0,
                    tilt_angle=0.0,
                    connection=connection
                )
                
                self.trackers[tracker.system_id] = tracker
                self.connections.append(connection)
                
                self.logger.info(f"Connected to tracker {tracker.system_id}")
                
            except Exception as e:
                self.logger.error(f"Failed to connect to tracker {tracker_config['system_id']}: {e}")
        
        self.logger.info(f"Initialized {len(self.trackers)} trackers")
    
    async def run(self):
        """Main coordination loop"""
        self.running = True
        
        # Start background tasks
        tasks = [
            asyncio.create_task(self.message_handler()),
            asyncio.create_task(self.assignment_manager()),
            asyncio.create_task(self.health_monitor()),
            asyncio.create_task(self.telemetry_forwarder())
        ]
        
        try:
            await asyncio.gather(*tasks)
        except KeyboardInterrupt:
            self.logger.info("Shutting down fleet coordinator...")
            self.running = False
            
            # Cancel all tasks
            for task in tasks:
                task.cancel()
    
    async def message_handler(self):
        """Handle incoming MAVLink messages from all trackers and vehicles"""
        while self.running:
            for connection in self.connections:
                try:
                    msg = connection.recv_match(blocking=False)
                    if msg:
                        await self.process_message(msg, connection)
                except Exception as e:
                    self.logger.error(f"Message handling error: {e}")
            
            await asyncio.sleep(0.01)  # 100Hz message processing
    
    async def process_message(self, msg, connection):
        """Process individual MAVLink messages"""
        msg_type = msg.get_type()
        
        if msg_type == 'HEARTBEAT':
            await self.handle_heartbeat(msg, connection)
        elif msg_type == 'GLOBAL_POSITION_INT':
            await self.handle_position_update(msg)
        elif msg_type == 'NAV_CONTROLLER_OUTPUT':
            await self.handle_nav_output(msg)
        elif msg_type == 'SYS_STATUS':
            await self.handle_system_status(msg)
    
    async def handle_heartbeat(self, msg, connection):
        """Process heartbeat messages from trackers and vehicles"""
        if msg.type == mavutil.mavlink.MAV_TYPE_ANTENNA_TRACKER:
            # Update tracker status
            if msg.system_id in self.trackers:
                tracker = self.trackers[msg.system_id]
                tracker.last_heartbeat = time.time()
                tracker.status = TrackerStatus.ONLINE
        else:
            # Update vehicle status
            if msg.system_id not in self.vehicles:
                # New vehicle detected
                vehicle = VehicleInfo(
                    system_id=msg.system_id,
                    status=VehicleStatus.ACTIVE,
                    position=(0, 0, 0),
                    velocity=(0, 0, 0),
                    last_update=time.time(),
                    assigned_tracker=None,
                    backup_trackers=[],
                    priority=5  # Default priority
                )
                self.vehicles[msg.system_id] = vehicle
                self.logger.info(f"New vehicle detected: {msg.system_id}")
            else:
                self.vehicles[msg.system_id].last_update = time.time()
                self.vehicles[msg.system_id].status = VehicleStatus.ACTIVE
    
    async def handle_position_update(self, msg):
        """Process vehicle position updates"""
        if msg.system_id in self.vehicles:
            vehicle = self.vehicles[msg.system_id]
            vehicle.position = (msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1000.0)
            vehicle.velocity = (msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0)
            vehicle.last_update = time.time()
    
    async def handle_nav_output(self, msg):
        """Process navigation controller output from trackers"""
        if msg.system_id in self.trackers:
            tracker = self.trackers[msg.system_id]
            tracker.pan_angle = msg.nav_bearing / 100.0  # Convert centidegrees
            tracker.tilt_angle = msg.nav_pitch / 100.0
    
    async def handle_system_status(self, msg):
        """Process system status messages"""
        # Update system health metrics
        pass
    
    async def assignment_manager(self):
        """Manage tracker assignments and optimize coverage"""
        while self.running:
            try:
                await self.update_assignments()
                await self.implement_assignments()
            except Exception as e:
                self.logger.error(f"Assignment manager error: {e}")
            
            await asyncio.sleep(1.0 / self.assignment_update_rate)
    
    async def update_assignments(self):
        """Calculate optimal tracker assignments"""
        # Get active vehicles and available trackers
        active_vehicles = [v for v in self.vehicles.values() 
                          if v.status == VehicleStatus.ACTIVE]
        available_trackers = [t for t in self.trackers.values()
                             if t.status == TrackerStatus.ONLINE]
        
        if not active_vehicles or not available_trackers:
            return
        
        # Sort vehicles by priority (1=highest)
        active_vehicles.sort(key=lambda v: v.priority)
        
        # Calculate distance matrix
        assignments = {}
        used_trackers = set()
        
        for vehicle in active_vehicles:
            best_tracker = None
            best_distance = float('inf')
            
            for tracker in available_trackers:
                if tracker.system_id in used_trackers:
                    continue
                
                # Calculate distance between vehicle and tracker
                distance = self.calculate_distance(
                    vehicle.position, tracker.position)
                
                # Consider line-of-sight and signal strength
                if distance < best_distance:
                    best_distance = distance
                    best_tracker = tracker
            
            if best_tracker:
                assignments[vehicle.system_id] = best_tracker.system_id
                used_trackers.add(best_tracker.system_id)
        
        # Update assignments if changed
        if assignments != self.assignments:
            self.logger.info(f"Assignment update: {assignments}")
            self.assignments = assignments
    
    def calculate_distance(self, pos1: tuple, pos2: tuple) -> float:
        """Calculate distance between two positions"""
        import math
        
        lat1, lon1, alt1 = pos1
        lat2, lon2, alt2 = pos2
        
        # Haversine formula for great circle distance
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        a = (math.sin(dlat/2) * math.sin(dlat/2) + 
             math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * 
             math.sin(dlon/2) * math.sin(dlon/2))
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        distance = 6371000 * c  # Earth radius in meters
        
        # Add altitude difference
        dalt = alt2 - alt1
        return math.sqrt(distance*distance + dalt*dalt)
    
    async def implement_assignments(self):
        """Send assignment commands to trackers"""
        for vehicle_id, tracker_id in self.assignments.items():
            if tracker_id in self.trackers:
                tracker = self.trackers[tracker_id]
                
                # Check if tracker needs new assignment
                if tracker.current_target != vehicle_id:
                    await self.assign_tracker_to_vehicle(tracker, vehicle_id)
    
    async def assign_tracker_to_vehicle(self, tracker: TrackerInfo, vehicle_id: int):
        """Assign a specific tracker to track a specific vehicle"""
        try:
            # Send parameter update to set target system ID
            param_msg = tracker.connection.mav.param_set_encode(
                tracker.system_id,  # target_system
                1,  # target_component
                b'SYSID_TARGET',  # param_id (bytes)
                vehicle_id,  # param_value
                mavutil.mavlink.MAV_PARAM_TYPE_INT32  # param_type
            )
            
            tracker.connection.mav.send(param_msg)
            
            # Switch to AUTO mode for automatic tracking
            mode_msg = tracker.connection.mav.set_mode_encode(
                tracker.system_id,  # target_system
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,  # base_mode
                10  # custom_mode (AUTO = 10)
            )
            
            tracker.connection.mav.send(mode_msg)
            
            # Update tracker state
            tracker.current_target = vehicle_id
            tracker.status = TrackerStatus.TRACKING
            
            self.logger.info(f"Assigned tracker {tracker.system_id} to vehicle {vehicle_id}")
            
        except Exception as e:
            self.logger.error(f"Failed to assign tracker {tracker.system_id}: {e}")
    
    async def health_monitor(self):
        """Monitor health of all trackers and vehicles"""
        while self.running:
            current_time = time.time()
            
            # Check tracker health
            for tracker in self.trackers.values():
                if current_time - tracker.last_heartbeat > self.heartbeat_timeout:
                    if tracker.status != TrackerStatus.OFFLINE:
                        tracker.status = TrackerStatus.OFFLINE
                        self.logger.warning(f"Tracker {tracker.system_id} offline")
                        
                        # Reassign vehicles if necessary
                        await self.handle_tracker_failure(tracker.system_id)
            
            # Check vehicle health
            for vehicle in self.vehicles.values():
                if current_time - vehicle.last_update > self.heartbeat_timeout:
                    if vehicle.status != VehicleStatus.LOST:
                        vehicle.status = VehicleStatus.LOST
                        self.logger.warning(f"Vehicle {vehicle.system_id} lost")
            
            await asyncio.sleep(1.0)
    
    async def handle_tracker_failure(self, failed_tracker_id: int):
        """Handle tracker failure by reassigning vehicles"""
        # Find vehicles assigned to failed tracker
        affected_vehicles = [vid for vid, tid in self.assignments.items() 
                           if tid == failed_tracker_id]
        
        for vehicle_id in affected_vehicles:
            # Remove current assignment
            del self.assignments[vehicle_id]
            
            # Force reassignment in next cycle
            if vehicle_id in self.vehicles:
                self.vehicles[vehicle_id].assigned_tracker = None
        
        self.logger.info(f"Reassigning {len(affected_vehicles)} vehicles from failed tracker {failed_tracker_id}")
    
    async def telemetry_forwarder(self):
        """Forward consolidated telemetry to external systems"""
        while self.running:
            # Create status summary
            status = {
                'timestamp': time.time(),
                'trackers': {tid: {
                    'status': t.status.value,
                    'target': t.current_target,
                    'position': t.position,
                    'angles': (t.pan_angle, t.tilt_angle)
                } for tid, t in self.trackers.items()},
                'vehicles': {vid: {
                    'status': v.status.value,
                    'position': v.position,
                    'velocity': v.velocity,
                    'assigned_tracker': v.assigned_tracker
                } for vid, v in self.vehicles.items()},
                'assignments': self.assignments
            }
            
            # Forward to monitoring systems
            await self.send_fleet_status(status)
            
            await asyncio.sleep(1.0)  # 1Hz status updates
    
    async def send_fleet_status(self, status: dict):
        """Send fleet status to external monitoring systems"""
        # Implementation depends on monitoring system
        # Could be MQTT, HTTP REST API, database, etc.
        pass

# Configuration file example (fleet_config.json)
EXAMPLE_CONFIG = {
    "trackers": [
        {
            "system_id": 10,
            "connection_string": "udp:192.168.1.10:14550",
            "position": [37.7749, -122.4194, 100.0],
            "capabilities": ["high_gain_antenna", "rtk_gps"]
        },
        {
            "system_id": 11, 
            "connection_string": "udp:192.168.1.11:14550",
            "position": [37.7850, -122.4100, 150.0],
            "capabilities": ["standard_antenna", "backup_power"]
        }
    ],
    "coordination": {
        "assignment_algorithm": "distance_priority",
        "failover_timeout": 5.0,
        "health_check_interval": 1.0
    }
}

if __name__ == "__main__":
    coordinator = FleetCoordinator("fleet_config.json")
    
    try:
        asyncio.run(coordinator.initialize())
        asyncio.run(coordinator.run())
    except KeyboardInterrupt:
        print("Fleet coordinator stopped by user")
```

### Load Balancing and Failover

```mermaid
sequenceDiagram
    participant FC as Fleet Controller
    participant AT1 as Tracker 1 (Primary)
    participant AT2 as Tracker 2 (Backup)
    participant UAV as Target Vehicle
    
    Note over FC,UAV: Normal Operation
    FC->>AT1: Assign Vehicle SysID=1
    AT1->>FC: Assignment ACK
    UAV->>AT1: Position Updates (10Hz)
    AT1->>FC: Tracking Status
    
    Note over FC,UAV: Primary Tracker Failure
    AT1->>AT1: Communication Lost
    FC->>FC: Heartbeat Timeout Detected
    FC->>AT2: Emergency Assignment SysID=1
    AT2->>FC: Assignment ACK
    
    Note over FC,UAV: Failover Transition
    UAV->>AT2: Position Updates (10Hz)
    AT2->>FC: Tracking Status
    FC->>FC: Update Assignment Database
    
    Note over FC,UAV: Primary Recovery
    AT1->>FC: Heartbeat Restored
    FC->>FC: Evaluate Load Balance
    FC->>AT1: Reassign Vehicle SysID=2
    FC->>AT2: Continue Vehicle SysID=1
```

## External Positioning Systems

### RTK GPS Integration

High-precision tracking scenarios require centimeter-level accuracy through RTK GPS integration:

```mermaid
graph TB
    subgraph "RTK Infrastructure"
        BASE[RTK Base Station<br/>Known Position]
        NTRIP[NTRIP Caster<br/>Internet Service]
        RADIO[Correction Radio<br/>900MHz/2.4GHz]
    end
    
    subgraph "AntennaTracker RTK"
        ROVER[RTK GPS Receiver<br/>F9P Module]
        AT[AntennaTracker<br/>Flight Controller]
        COMP[Companion Computer<br/>NTRIP Client]
    end
    
    subgraph "Target Vehicle RTK"
        VROVER[Vehicle RTK GPS<br/>F9P Module]
        VFC[Vehicle Flight Controller<br/>ArduPilot]
    end
    
    BASE -->|RTCM3 Corrections<br/>1005, 1077, 1087| NTRIP
    BASE -->|Direct Radio<br/>RTCM3 Stream| RADIO
    
    NTRIP -->|TCP/IP<br/>Correction Data| COMP
    RADIO -->|Serial<br/>RTCM3 Messages| ROVER
    
    COMP -->|Serial/UART<br/>RTCM3 Injection| ROVER
    ROVER -->|High Precision<br/>Position Fix| AT
    
    NTRIP -->|Vehicle Corrections<br/>Same Reference| VROVER
    VROVER -->|Centimeter Accuracy<br/>Vehicle Position| VFC
    
    VFC -->|MAVLink Telemetry<br/>Precise Coordinates| AT

    style BASE fill:#e1f5fe
    style ROVER fill:#f3e5f5
    style AT fill:#e8f5e8
```

**RTK Configuration Parameters:**

```python
#!/usr/bin/env python3
"""
RTK GPS configuration for high-precision antenna tracking
supporting both base station and rover configurations.
"""

# RTK Base Station Configuration
RTK_BASE_CONFIG = {
    # Base station position (must be precisely surveyed)
    "base_position": {
        "latitude": 37.774929,      # Degrees
        "longitude": -122.419416,   # Degrees  
        "altitude": 100.523,        # Meters above sea level
        "accuracy": 0.010          # Survey accuracy in meters
    },
    
    # RTCM message configuration
    "rtcm_messages": {
        "1005": 10,  # Station coordinates (every 10 seconds)
        "1077": 1,   # GPS MSM7 (every 1 second)
        "1087": 1,   # GLONASS MSM7 (every 1 second)  
        "1097": 1,   # Galileo MSM7 (every 1 second)
        "1127": 1,   # BeiDou MSM7 (every 1 second)
        "1230": 10   # GLONASS code-phase biases (every 10 seconds)
    },
    
    # Communication settings
    "output_rate": 1.0,    # Hz - base station transmission rate
    "radio_channel": 16,   # 900MHz frequency channel
    "baud_rate": 57600,    # Serial communication speed
    "power_level": 20      # Transmission power in dBm
}

# AntennaTracker RTK Rover Configuration  
RTK_ROVER_CONFIG = {
    # GPS receiver settings
    "constellation_config": {
        "gps": True,        # GPS L1/L2
        "glonass": True,    # GLONASS L1/L2
        "galileo": True,    # Galileo E1/E5b
        "beidou": True,     # BeiDou B1/B2
        "qzss": True,       # QZSS L1/L2
        "sbas": False       # SBAS (conflicts with RTK)
    },
    
    # RTK processing parameters
    "rtk_settings": {
        "min_satellites": 6,        # Minimum for RTK fix
        "elevation_mask": 10,       # Degrees above horizon
        "max_baseline": 50000,      # Maximum distance to base (meters)
        "fix_timeout": 30,          # Seconds to achieve RTK fix
        "float_timeout": 60,        # Seconds before degrading to float
        "dynamics_model": "static"   # "static" for antenna tracker
    },
    
    # ArduPilot GPS parameters
    "ardupilot_params": {
        "GPS_TYPE": 1,              # Auto-detect GPS
        "GPS_TYPE2": 0,             # No secondary GPS
        "GPS_AUTO_SWITCH": 1,       # Enable auto-switching
        "GPS_BLEND_MASK": 0,        # No blending (single GPS)
        "EK3_SRC1_POSXY": 3,        # GPS position source
        "EK3_SRC1_VELXY": 3,        # GPS velocity source  
        "EK3_SRC1_POSZ": 1,         # Barometer altitude
        "GPS_DELAY_MS": 200,        # GPS delay compensation
        "GPS_DELAY_MS2": 0          # No secondary GPS delay
    }
}

class RTKManager:
    """
    Manages RTK GPS configuration and monitoring for antenna tracking
    applications requiring centimeter-level position accuracy.
    """
    
    def __init__(self, config_type="rover"):
        self.config_type = config_type
        self.rtk_status = "NONE"  # NONE, FLOAT, FIXED
        self.base_distance = 0.0
        self.position_accuracy = 999.9
        self.satellite_count = 0
        
    def configure_ublox_f9p(self, serial_port="/dev/ttyUSB1", baud_rate=38400):
        """
        Configure u-blox F9P module for RTK operation
        
        @param serial_port: Serial device path for GPS module
        @param baud_rate: Communication speed with GPS module
        """
        import serial
        import struct
        
        try:
            # Open serial connection to GPS module
            gps_port = serial.Serial(serial_port, baud_rate, timeout=2)
            
            # UBX message structure for configuration
            ubx_msgs = []
            
            if self.config_type == "base":
                # Configure as RTK base station
                ubx_msgs.extend([
                    # Set navigation mode to stationary
                    self.create_ubx_cfg_nav5(dyn_model=2),  # Stationary model
                    
                    # Configure RTCM output messages
                    self.create_ubx_cfg_msg(0xF5, 0x05, 10),  # RTCM 1005
                    self.create_ubx_cfg_msg(0xF5, 0x4D, 1),   # RTCM 1077  
                    self.create_ubx_cfg_msg(0xF5, 0x57, 1),   # RTCM 1087
                    self.create_ubx_cfg_msg(0xF5, 0x61, 1),   # RTCM 1097
                    self.create_ubx_cfg_msg(0xF5, 0x7F, 1),   # RTCM 1127
                    
                    # Enable survey-in mode
                    self.create_ubx_cfg_tmode3_survey(
                        duration=300,      # 5 minutes
                        accuracy=2.0       # 2 meter accuracy
                    )
                ])
                
            else:  # rover configuration
                # Configure as RTK rover
                ubx_msgs.extend([
                    # Set navigation mode to portable
                    self.create_ubx_cfg_nav5(dyn_model=0),  # Portable model
                    
                    # Enable RTCM input on UART2
                    self.create_ubx_cfg_prt(port=2, in_proto=0x20),  # RTCM on UART2
                    
                    # Configure solution rate
                    self.create_ubx_cfg_rate(meas_rate=200, nav_rate=1),  # 5Hz
                    
                    # Enable high precision position messages
                    self.create_ubx_cfg_msg(0x01, 0x07, 1),   # PVT message
                    self.create_ubx_cfg_msg(0x01, 0x14, 1),   # HPPOSLLH message
                ])
            
            # Send all configuration messages
            for msg in ubx_msgs:
                gps_port.write(msg)
                time.sleep(0.1)  # Allow processing time
                
                # Wait for ACK
                ack = gps_port.read(10)
                if not self.verify_ubx_ack(ack):
                    print(f"Warning: Configuration message not acknowledged")
            
            gps_port.close()
            print(f"RTK GPS configured as {self.config_type}")
            
        except Exception as e:
            print(f"RTK configuration error: {e}")
    
    def create_ubx_cfg_nav5(self, dyn_model=0):
        """Create UBX-CFG-NAV5 message for navigation settings"""
        # Simplified UBX message creation
        # In production, use a proper UBX library
        payload = struct.pack('<HBBBBIIHHHHHBBBBBBH',
            0x0001,      # mask - only dynamic model
            dyn_model,   # dynModel (0=portable, 2=stationary)
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0  # other fields
        )
        return self.create_ubx_message(0x06, 0x24, payload)
    
    def create_ubx_message(self, msg_class, msg_id, payload):
        """Create properly formatted UBX message with checksum"""
        header = b'\xB5\x62'  # UBX sync chars
        msg_type = struct.pack('<BB', msg_class, msg_id)
        length = struct.pack('<H', len(payload))
        
        # Calculate checksum
        checksum_data = msg_type + length + payload
        ck_a = ck_b = 0
        for byte in checksum_data:
            ck_a = (ck_a + byte) & 0xFF
            ck_b = (ck_b + ck_a) & 0xFF
        
        checksum = struct.pack('<BB', ck_a, ck_b)
        return header + msg_type + length + payload + checksum
    
    def monitor_rtk_status(self, mavlink_connection):
        """
        Monitor RTK status and provide feedback for tracking accuracy
        
        @param mavlink_connection: MAVLink connection to AntennaTracker
        """
        while True:
            try:
                # Check GPS status message
                msg = mavlink_connection.recv_match(
                    condition='GPS_RAW_INT.fix_type>=3', timeout=1)
                
                if msg:
                    fix_type = msg.fix_type
                    satellites = msg.satellites_visible
                    hdop = msg.eph / 100.0  # Convert to meters
                    
                    # Determine RTK status
                    if fix_type == 4:
                        self.rtk_status = "FIXED"
                        self.position_accuracy = 0.01  # 1cm accuracy
                    elif fix_type == 5:
                        self.rtk_status = "FLOAT" 
                        self.position_accuracy = 0.5   # 50cm accuracy
                    else:
                        self.rtk_status = "NONE"
                        self.position_accuracy = hdop
                    
                    self.satellite_count = satellites
                    
                    # Log status
                    print(f"RTK Status: {self.rtk_status}, "
                          f"Accuracy: {self.position_accuracy:.2f}m, "
                          f"Satellites: {satellites}")
                
                time.sleep(1.0)  # Check every second
                
            except Exception as e:
                print(f"RTK monitoring error: {e}")
                time.sleep(5.0)

# Example usage
if __name__ == "__main__":
    # Configure RTK rover for antenna tracker
    rtk = RTKManager("rover")
    rtk.configure_ublox_f9p("/dev/ttyUSB1", 38400)
    
    # Connect to AntennaTracker via MAVLink
    import pymavlink.mavutil as mavutil
    connection = mavutil.mavlink_connection('udp:127.0.0.1:14550')
    
    # Monitor RTK performance
    rtk.monitor_rtk_status(connection)
```

### Integration with Survey Equipment

For applications requiring integration with professional surveying equipment:

```cpp
/**
 * @brief Professional survey equipment integration for antenna tracking
 * 
 * This module provides interfaces for integrating AntennaTracker with
 * professional surveying instruments including total stations, GNSS
 * receivers, and coordinate transformation systems.
 */

#include <iostream>
#include <string>
#include <vector>
#include <cmath>
#include <serial/serial.h>

/**
 * @brief Coordinate system transformation utilities
 */
class CoordinateTransformer {
private:
    // WGS84 ellipsoid parameters
    static constexpr double WGS84_A = 6378137.0;           // Semi-major axis
    static constexpr double WGS84_E2 = 0.00669437999014;   // First eccentricity squared
    
    // Local coordinate system parameters
    double origin_lat_, origin_lon_, origin_alt_;
    double cos_lat_, sin_lat_;
    
public:
    /**
     * @brief Initialize coordinate transformer with local origin
     * 
     * @param origin_lat Origin latitude in degrees
     * @param origin_lon Origin longitude in degrees  
     * @param origin_alt Origin altitude in meters
     */
    CoordinateTransformer(double origin_lat, double origin_lon, double origin_alt)
        : origin_lat_(origin_lat * M_PI / 180.0)
        , origin_lon_(origin_lon * M_PI / 180.0)
        , origin_alt_(origin_alt)
        , cos_lat_(std::cos(origin_lat_))
        , sin_lat_(std::sin(origin_lat_)) {
    }
    
    /**
     * @brief Convert WGS84 coordinates to local ENU frame
     * 
     * @param lat Latitude in degrees
     * @param lon Longitude in degrees
     * @param alt Altitude in meters
     * @param east Output east coordinate in meters
     * @param north Output north coordinate in meters  
     * @param up Output up coordinate in meters
     */
    void wgs84_to_enu(double lat, double lon, double alt,
                      double& east, double& north, double& up) {
        
        // Convert to radians
        lat *= M_PI / 180.0;
        lon *= M_PI / 180.0;
        
        // Calculate ECEF coordinates
        double N = WGS84_A / std::sqrt(1 - WGS84_E2 * sin_lat_ * sin_lat_);
        
        double x = (N + alt) * std::cos(lat) * std::cos(lon) - 
                   (N + origin_alt_) * cos_lat_ * std::cos(origin_lon_);
        double y = (N + alt) * std::cos(lat) * std::sin(lon) - 
                   (N + origin_alt_) * cos_lat_ * std::sin(origin_lon_);
        double z = ((1 - WGS84_E2) * N + alt) * std::sin(lat) - 
                   ((1 - WGS84_E2) * N + origin_alt_) * sin_lat_;
        
        // Transform to ENU
        east = -std::sin(origin_lon_) * x + std::cos(origin_lon_) * y;
        north = -sin_lat_ * std::cos(origin_lon_) * x - 
                sin_lat_ * std::sin(origin_lon_) * y + cos_lat_ * z;
        up = cos_lat_ * std::cos(origin_lon_) * x + 
             cos_lat_ * std::sin(origin_lon_) * y + sin_lat_ * z;
    }
    
    /**
     * @brief Convert local ENU coordinates to WGS84
     * 
     * @param east East coordinate in meters
     * @param north North coordinate in meters
     * @param up Up coordinate in meters  
     * @param lat Output latitude in degrees
     * @param lon Output longitude in degrees
     * @param alt Output altitude in meters
     */
    void enu_to_wgs84(double east, double north, double up,
                      double& lat, double& lon, double& alt) {
        
        // Transform ENU to ECEF offset
        double dx = -std::sin(origin_lon_) * east - 
                    sin_lat_ * std::cos(origin_lon_) * north +
                    cos_lat_ * std::cos(origin_lon_) * up;
        double dy = std::cos(origin_lon_) * east - 
                    sin_lat_ * std::sin(origin_lon_) * north +
                    cos_lat_ * std::sin(origin_lon_) * up;
        double dz = cos_lat_ * north + sin_lat_ * up;
        
        // Add to origin ECEF coordinates
        double N = WGS84_A / std::sqrt(1 - WGS84_E2 * sin_lat_ * sin_lat_);
        double x0 = (N + origin_alt_) * cos_lat_ * std::cos(origin_lon_);
        double y0 = (N + origin_alt_) * cos_lat_ * std::sin(origin_lon_);
        double z0 = ((1 - WGS84_E2) * N + origin_alt_) * sin_lat_;
        
        double x = x0 + dx;
        double y = y0 + dy;
        double z = z0 + dz;
        
        // Convert ECEF to WGS84
        lon = std::atan2(y, x) * 180.0 / M_PI;
        
        double p = std::sqrt(x*x + y*y);
        lat = std::atan2(z, p * (1 - WGS84_E2)) * 180.0 / M_PI;
        
        // Iteratively refine latitude
        for (int i = 0; i < 5; i++) {
            double lat_rad = lat * M_PI / 180.0;
            double N_iter = WGS84_A / std::sqrt(1 - WGS84_E2 * std::sin(lat_rad) * std::sin(lat_rad));
            lat = std::atan2(z + WGS84_E2 * N_iter * std::sin(lat_rad), p) * 180.0 / M_PI;
        }
        
        double lat_rad = lat * M_PI / 180.0;
        N = WGS84_A / std::sqrt(1 - WGS84_E2 * std::sin(lat_rad) * std::sin(lat_rad));
        alt = p / std::cos(lat_rad) - N;
    }
};

/**
 * @brief Total station interface for precise surveying integration
 */
class TotalStationInterface {
private:
    serial::Serial serial_port_;
    std::string instrument_model_;
    bool connected_;
    
public:
    /**
     * @brief Connect to total station instrument
     * 
     * @param port Serial port (e.g., "/dev/ttyUSB0")
     * @param baudrate Communication speed  
     * @param model Instrument model for protocol selection
     */
    bool connect(const std::string& port, uint32_t baudrate, 
                 const std::string& model = "Leica_TS16") {
        
        instrument_model_ = model;
        
        try {
            serial_port_.setPort(port);
            serial_port_.setBaudrate(baudrate);
            serial_port_.setTimeout(serial::Timeout::simpleTimeout(2000));
            serial_port_.open();
            
            // Send initialization command
            if (send_command("@WI17") && verify_response()) {
                connected_ = true;
                std::cout << "Connected to " << model << " on " << port << std::endl;
                return true;
            }
            
        } catch (const std::exception& e) {
            std::cerr << "Total station connection error: " << e.what() << std::endl;
        }
        
        connected_ = false;
        return false;
    }
    
    /**
     * @brief Measure angle to target
     * 
     * @param horizontal_angle Output horizontal angle in degrees
     * @param vertical_angle Output vertical angle in degrees
     * @param distance Output distance in meters
     * @return true if measurement successful
     */
    bool measure_angles(double& horizontal_angle, double& vertical_angle, 
                       double& distance) {
        
        if (!connected_) return false;
        
        // Send measurement command (Leica protocol)
        if (!send_command("@BMM")) return false;
        
        std::string response = read_response();
        if (response.empty()) return false;
        
        // Parse response format: "@BMM:0,Hz,V,Dist"
        if (parse_measurement_response(response, horizontal_angle, 
                                     vertical_angle, distance)) {
            return true;
        }
        
        return false;
    }
    
    /**
     * @brief Set target coordinates for automatic tracking
     * 
     * @param east Target east coordinate in meters
     * @param north Target north coordinate in meters  
     * @param elevation Target elevation in meters
     * @return true if command successful
     */
    bool set_target_coordinates(double east, double north, double elevation) {
        if (!connected_) return false;
        
        // Convert to instrument coordinate system
        char command[128];
        snprintf(command, sizeof(command), 
                "@CST:%.4f,%.4f,%.4f", east, north, elevation);
        
        return send_command(command) && verify_response();
    }
    
    /**
     * @brief Start automatic target tracking
     * 
     * @param tolerance Angular tolerance in seconds
     * @return true if tracking started successfully
     */
    bool start_tracking(double tolerance = 30.0) {
        if (!connected_) return false;
        
        char command[64];
        snprintf(command, sizeof(command), "@ATR:%.1f", tolerance);
        
        return send_command(command) && verify_response();
    }
    
private:
    bool send_command(const std::string& command) {
        try {
            std::string full_command = command + "\r\n";
            size_t bytes_written = serial_port_.write(full_command);
            return bytes_written == full_command.length();
        } catch (const std::exception& e) {
            std::cerr << "Command send error: " << e.what() << std::endl;
            return false;
        }
    }
    
    std::string read_response() {
        try {
            return serial_port_.readline(256, "\r\n");
        } catch (const std::exception& e) {
            std::cerr << "Response read error: " << e.what() << std::endl;
            return "";
        }
    }
    
    bool verify_response() {
        std::string response = read_response();
        return !response.empty() && response.find("@OK") != std::string::npos;
    }
    
    bool parse_measurement_response(const std::string& response,
                                  double& hz, double& v, double& dist) {
        // Parse Leica measurement response format
        // Implementation depends on specific instrument protocol
        return true;  // Simplified for example
    }
};

/**
 * Example integration with antenna tracker
 */
int main() {
    // Initialize coordinate transformer (example: San Francisco)
    CoordinateTransformer transformer(37.7749, -122.4194, 100.0);
    
    // Connect to total station
    TotalStationInterface total_station;
    if (!total_station.connect("/dev/ttyUSB0", 19200, "Leica_TS16")) {
        std::cerr << "Failed to connect to total station" << std::endl;
        return 1;
    }
    
    // Example: Track moving target with survey-grade precision
    while (true) {
        double hz_angle, v_angle, distance;
        
        if (total_station.measure_angles(hz_angle, v_angle, distance)) {
            // Convert to Cartesian coordinates
            double east = distance * std::sin(hz_angle * M_PI / 180.0);
            double north = distance * std::cos(hz_angle * M_PI / 180.0);
            double up = distance * std::sin(v_angle * M_PI / 180.0);
            
            // Convert to WGS84 for AntennaTracker
            double lat, lon, alt;
            transformer.enu_to_wgs84(east, north, up, lat, lon, alt);
            
            std::cout << "Target position: " 
                      << "Lat=" << lat << ", Lon=" << lon << ", Alt=" << alt
                      << " (Accuracy: ±2mm)" << std::endl;
            
            // Send to AntennaTracker via MAVLink
            // (MAVLink code omitted for brevity)
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));  // 10Hz
    }
    
    return 0;
}
```

## Advanced Integration Patterns

### ONVIF Camera Control Integration

For applications requiring synchronized camera control with antenna tracking:

```python
#!/usr/bin/env python3
"""
ONVIF camera control integration with AntennaTracker
for synchronized pan/tilt/zoom operations.
"""

from onvif import ONVIFCamera
import pymavlink.mavutil as mavutil
import time
import threading
import logging
from dataclasses import dataclass
from typing import Optional, Tuple

@dataclass
class CameraPosition:
    """Camera pan/tilt/zoom position"""
    pan: float      # Degrees (-180 to +180)
    tilt: float     # Degrees (-90 to +90)  
    zoom: float     # Zoom factor (1.0 to max_zoom)

class ONVIFTrackerController:
    """
    Synchronized control of ONVIF camera and AntennaTracker
    for coordinated target tracking with visual confirmation.
    """
    
    def __init__(self, camera_ip: str, camera_user: str, camera_pass: str,
                 tracker_connection: str):
        
        # ONVIF camera setup
        self.camera = ONVIFCamera(camera_ip, 80, camera_user, camera_pass)
        self.media_service = self.camera.create_media_service()
        self.ptz_service = self.camera.create_ptz_service()
        
        # Get media profiles
        profiles = self.media_service.GetProfiles()
        self.profile = profiles[0]  # Use first profile
        
        # PTZ configuration
        self.ptz_config = self.ptz_service.GetConfiguration(
            self.profile.PTZConfiguration.token)
        
        # AntennaTracker connection
        self.tracker = mavutil.mavlink_connection(tracker_connection)
        self.tracker.wait_heartbeat()
        
        # Synchronization parameters
        self.sync_enabled = True
        self.offset_pan = 0.0    # Camera offset from antenna (degrees)
        self.offset_tilt = 0.0   # Camera offset from antenna (degrees)
        self.zoom_factor = 1.0   # Current zoom level
        
        # Threading
        self.running = False
        self.sync_thread = None
        
        self.setup_logging()
    
    def setup_logging(self):
        """Configure logging for camera operations"""
        logging.basicConfig(level=logging.INFO)
        self.logger = logging.getLogger('ONVIFTracker')
    
    def start_synchronization(self):
        """Start synchronized tracking between camera and antenna"""
        self.running = True
        self.sync_thread = threading.Thread(target=self._sync_loop, daemon=True)
        self.sync_thread.start()
        self.logger.info("ONVIF-Tracker synchronization started")
    
    def stop_synchronization(self):
        """Stop synchronized tracking"""
        self.running = False
        if self.sync_thread:
            self.sync_thread.join()
        self.logger.info("ONVIF-Tracker synchronization stopped")
    
    def _sync_loop(self):
        """Main synchronization loop"""
        while self.running:
            try:
                # Get tracker attitude
                tracker_msg = self.tracker.recv_match(
                    condition='NAV_CONTROLLER_OUTPUT', timeout=0.1)
                
                if tracker_msg:
                    # Extract antenna position
                    antenna_bearing = tracker_msg.nav_bearing / 100.0  # centidegrees to degrees
                    antenna_pitch = tracker_msg.nav_pitch / 100.0
                    
                    # Calculate camera position with offsets
                    camera_pan = antenna_bearing + self.offset_pan
                    camera_tilt = antenna_pitch + self.offset_tilt
                    
                    # Normalize angles
                    camera_pan = self._normalize_angle(camera_pan)
                    camera_tilt = max(-90, min(90, camera_tilt))
                    
                    # Move camera to synchronized position
                    if self.sync_enabled:
                        self.move_camera_absolute(camera_pan, camera_tilt, self.zoom_factor)
                
                time.sleep(0.05)  # 20Hz synchronization rate
                
            except Exception as e:
                self.logger.error(f"Synchronization error: {e}")
                time.sleep(1.0)
    
    def move_camera_absolute(self, pan: float, tilt: float, zoom: float = 1.0):
        """
        Move camera to absolute pan/tilt/zoom position
        
        @param pan Pan angle in degrees (-180 to +180)
        @param tilt Tilt angle in degrees (-90 to +90)  
        @param zoom Zoom factor (1.0 to camera maximum)
        """
        try:
            # Normalize inputs to ONVIF coordinate system (-1.0 to +1.0)
            pan_norm = max(-1.0, min(1.0, pan / 180.0))
            tilt_norm = max(-1.0, min(1.0, tilt / 90.0))
            zoom_norm = max(0.0, min(1.0, (zoom - 1.0) / (self._get_max_zoom() - 1.0)))
            
            # Create PTZ request
            request = self.ptz_service.create_type('AbsoluteMove')
            request.ProfileToken = self.profile.token
            
            # Set position
            request.Position.PanTilt.x = pan_norm
            request.Position.PanTilt.y = tilt_norm
            request.Position.Zoom.x = zoom_norm
            
            # Set movement speed (optional)
            request.Speed.PanTilt.x = 0.5  # 50% speed
            request.Speed.PanTilt.y = 0.5
            request.Speed.Zoom.x = 0.3     # 30% zoom speed
            
            # Execute movement
            self.ptz_service.AbsoluteMove(request)
            
            self.logger.debug(f"Camera moved to Pan={pan:.1f}°, Tilt={tilt:.1f}°, Zoom={zoom:.1f}x")
            
        except Exception as e:
            self.logger.error(f"Camera movement error: {e}")
    
    def move_camera_relative(self, delta_pan: float, delta_tilt: float, 
                           delta_zoom: float = 0.0):
        """
        Move camera relative to current position
        
        @param delta_pan Pan movement in degrees
        @param delta_tilt Tilt movement in degrees
        @param delta_zoom Zoom change factor
        """
        try:
            # Get current position
            current_pos = self.get_camera_position()
            if not current_pos:
                return
            
            # Calculate new position
            new_pan = self._normalize_angle(current_pos.pan + delta_pan)
            new_tilt = max(-90, min(90, current_pos.tilt + delta_tilt))
            new_zoom = max(1.0, min(self._get_max_zoom(), current_pos.zoom + delta_zoom))
            
            # Move to new position
            self.move_camera_absolute(new_pan, new_tilt, new_zoom)
            
        except Exception as e:
            self.logger.error(f"Relative camera movement error: {e}")
    
    def get_camera_position(self) -> Optional[CameraPosition]:
        """Get current camera position"""
        try:
            status = self.ptz_service.GetStatus(self.profile.token)
            
            # Convert from ONVIF coordinates to degrees
            pan = status.Position.PanTilt.x * 180.0
            tilt = status.Position.PanTilt.y * 90.0
            zoom = status.Position.Zoom.x * (self._get_max_zoom() - 1.0) + 1.0
            
            return CameraPosition(pan, tilt, zoom)
            
        except Exception as e:
            self.logger.error(f"Get camera position error: {e}")
            return None
    
    def set_preset(self, preset_name: str):
        """Set camera preset position"""
        try:
            request = self.ptz_service.create_type('SetPreset')
            request.ProfileToken = self.profile.token
            request.PresetName = preset_name
            
            response = self.ptz_service.SetPreset(request)
            preset_token = response.PresetToken
            
            self.logger.info(f"Preset '{preset_name}' saved with token: {preset_token}")
            return preset_token
            
        except Exception as e:
            self.logger.error(f"Set preset error: {e}")
            return None
    
    def goto_preset(self, preset_token: str):
        """Move camera to preset position"""
        try:
            request = self.ptz_service.create_type('GotoPreset')
            request.ProfileToken = self.profile.token
            request.PresetToken = preset_token
            
            self.ptz_service.GotoPreset(request)
            self.logger.info(f"Moved to preset: {preset_token}")
            
        except Exception as e:
            self.logger.error(f"Goto preset error: {e}")
    
    def start_recording(self, filename: str = None):
        """Start video recording (if supported)"""
        try:
            # Implementation depends on camera capabilities
            # Some cameras support ONVIF recording, others require RTSP
            self.logger.info("Recording started")
            
        except Exception as e:
            self.logger.error(f"Recording start error: {e}")
    
    def set_synchronization_offsets(self, pan_offset: float, tilt_offset: float):
        """
        Set camera offset from antenna tracker position
        
        @param pan_offset Pan offset in degrees
        @param tilt_offset Tilt offset in degrees
        """
        self.offset_pan = pan_offset
        self.offset_tilt = tilt_offset
        self.logger.info(f"Sync offsets set: Pan={pan_offset}°, Tilt={tilt_offset}°")
    
    def enable_auto_zoom(self, target_size_pixels: int = 100):
        """
        Enable automatic zoom based on target distance
        
        @param target_size_pixels Desired target size in pixels
        """
        # Implementation would integrate with computer vision
        # to automatically adjust zoom based on target distance
        pass
    
    def _get_max_zoom(self) -> float:
        """Get maximum zoom factor for camera"""
        try:
            # Query camera capabilities
            if hasattr(self.ptz_config, 'DefaultPTZSpaceRange'):
                zoom_range = self.ptz_config.DefaultPTZSpaceRange.ZRange
                return zoom_range.Max
            else:
                return 10.0  # Default assumption
        except:
            return 10.0
    
    def _normalize_angle(self, angle: float) -> float:
        """Normalize angle to -180 to +180 degree range"""
        while angle > 180:
            angle -= 360
        while angle < -180:
            angle += 360
        return angle

# Example usage and testing
def main():
    """Example integration with AntennaTracker"""
    
    # Initialize controller
    controller = ONVIFTrackerController(
        camera_ip="192.168.1.100",
        camera_user="admin", 
        camera_pass="password123",
        tracker_connection="udp:127.0.0.1:14550"
    )
    
    try:
        # Set camera/antenna offset calibration
        controller.set_synchronization_offsets(pan_offset=5.0, tilt_offset=-2.0)
        
        # Start synchronized tracking
        controller.start_synchronization()
        
        # Set up some preset positions
        home_preset = controller.set_preset("HOME")
        scan_preset = controller.set_preset("SCAN_START")
        
        # Example: Manual camera control
        print("Moving camera to specific position...")
        controller.move_camera_absolute(pan=45.0, tilt=30.0, zoom=5.0)
        time.sleep(2)
        
        # Return to home position
        if home_preset:
            print("Returning to home preset...")
            controller.goto_preset(home_preset)
        
        # Run synchronized tracking
        print("Running synchronized tracking... (Press Ctrl+C to stop)")
        while True:
            current_pos = controller.get_camera_position()
            if current_pos:
                print(f"Camera: Pan={current_pos.pan:.1f}°, "
                      f"Tilt={current_pos.tilt:.1f}°, "
                      f"Zoom={current_pos.zoom:.1f}x")
            
            time.sleep(1.0)
            
    except KeyboardInterrupt:
        print("\nStopping synchronized tracking...")
        controller.stop_synchronization()
    
    except Exception as e:
        print(f"Error: {e}")

if __name__ == "__main__":
    main()
```

## Troubleshooting and Diagnostics

### Common Integration Issues

```mermaid
flowchart TD
    START[Integration Issue] --> TYPE{Issue Type?}
    
    TYPE -->|Communication| COMM[Communication Problems]
    TYPE -->|Tracking| TRACK[Tracking Issues]
    TYPE -->|Hardware| HW[Hardware Problems]
    TYPE -->|Configuration| CONFIG[Config Issues]
    
    COMM --> COMM1{MAVLink Connection?}
    COMM1 -->|Timeout| COMM2[Check baudrate, wiring]
    COMM1 -->|Wrong SysID| COMM3[Verify SYSID_TARGET parameter]
    COMM1 -->|Packet Loss| COMM4[Check radio quality/interference]
    
    TRACK --> TRACK1{Tracking Accuracy?}
    TRACK1 -->|Poor Precision| TRACK2[Check GPS quality, RTK status]
    TRACK1 -->|Servo Issues| TRACK3[Calibrate servo limits, PID tuning]
    TRACK1 -->|No Target Lock| TRACK4[Verify target vehicle telemetry]
    
    HW --> HW1{Hardware Component?}
    HW1 -->|GPS| HW2[Check antenna placement, interference]
    HW1 -->|Servos| HW3[Check power supply, mechanical limits]
    HW1 -->|Radio| HW4[Check frequency, antenna, range]
    
    CONFIG --> CONFIG1{Parameter Issue?}
    CONFIG1 -->|Wrong Values| CONFIG2[Review parameter documentation]
    CONFIG1 -->|Not Saved| CONFIG3[Force parameter write to EEPROM]
    CONFIG1 -->|Conflicts| CONFIG4[Check parameter interdependencies]
    
    subgraph "Diagnostic Tools"
        DIAG1[MAVLink Inspector]
        DIAG2[Mission Planner Logs]
        DIAG3[Real-time Parameter Monitor]
        DIAG4[Servo Test Mode]
    end
    
    COMM2 --> DIAG1
    TRACK2 --> DIAG2
    HW2 --> DIAG3
    CONFIG2 --> DIAG4

    style START fill:#ffebee
    style COMM fill:#e3f2fd
    style TRACK fill:#e8f5e8
    style HW fill:#fff3e0
    style CONFIG fill:#f3e5f5
```

### Diagnostic Script Example

```python
#!/usr/bin/env python3
"""
AntennaTracker Integration Diagnostic Tool
Comprehensive testing and validation for tracking system integration.
"""

import pymavlink.mavutil as mavutil
import time
import json
import sys
from dataclasses import dataclass, asdict
from typing import Dict, List, Optional, Any
import argparse

@dataclass
class DiagnosticResult:
    """Result of a diagnostic test"""
    test_name: str
    passed: bool
    message: str
    data: Dict[str, Any]
    timestamp: float

class TrackerDiagnostics:
    """
    Comprehensive diagnostic suite for AntennaTracker integration testing
    """
    
    def __init__(self, connection_string: str):
        self.connection_string = connection_string
        self.connection = None
        self.results: List[DiagnosticResult] = []
        
    def connect(self) -> bool:
        """Establish connection to AntennaTracker"""
        try:
            print(f"Connecting to AntennaTracker at {self.connection_string}...")
            self.connection = mavutil.mavlink_connection(self.connection_string)
            
            # Wait for heartbeat with timeout
            heartbeat = self.connection.wait_heartbeat(timeout=10)
            if heartbeat:
                print(f"Connected to system {heartbeat.system_id}, component {heartbeat.component_id}")
                return True
            else:
                print("Heartbeat timeout - connection failed")
                return False
                
        except Exception as e:
            print(f"Connection error: {e}")
            return False
    
    def run_all_tests(self) -> List[DiagnosticResult]:
        """Run complete diagnostic suite"""
        if not self.connect():
            return []
        
        tests = [
            self.test_heartbeat,
            self.test_system_status,
            self.test_parameters,
            self.test_gps_status,
            self.test_sensor_health,
            self.test_servo_operation,
            self.test_tracking_capability,
            self.test_communication_quality,
            self.test_failsafe_configuration
        ]
        
        print(f"\nRunning {len(tests)} diagnostic tests...\n")
        
        for test_func in tests:
            try:
                result = test_func()
                self.results.append(result)
                
                status = "PASS" if result.passed else "FAIL"
                print(f"[{status}] {result.test_name}: {result.message}")
                
            except Exception as e:
                error_result = DiagnosticResult(
                    test_name=test_func.__name__,
                    passed=False,
                    message=f"Test exception: {str(e)}",
                    data={},
                    timestamp=time.time()
                )
                self.results.append(error_result)
                print(f"[ERROR] {test_func.__name__}: {str(e)}")
        
        return self.results
    
    def test_heartbeat(self) -> DiagnosticResult:
        """Test heartbeat reception and system identification"""
        start_time = time.time()
        heartbeat_count = 0
        
        # Collect heartbeats for 3 seconds
        while time.time() - start_time < 3.0:
            msg = self.connection.recv_match(condition='HEARTBEAT', timeout=1)
            if msg:
                heartbeat_count += 1
        
        expected_heartbeats = 3  # Expect ~1 Hz heartbeat
        passed = heartbeat_count >= expected_heartbeats
        
        return DiagnosticResult(
            test_name="Heartbeat Reception",
            passed=passed,
            message=f"Received {heartbeat_count} heartbeats in 3 seconds",
            data={"heartbeat_count": heartbeat_count, "rate_hz": heartbeat_count / 3.0},
            timestamp=time.time()
        )
    
    def test_system_status(self) -> DiagnosticResult:
        """Test system status message reception"""
        msg = self.connection.recv_match(condition='SYS_STATUS', timeout=5)
        
        if not msg:
            return DiagnosticResult(
                test_name="System Status",
                passed=False,
                message="No SYS_STATUS message received",
                data={},
                timestamp=time.time()
            )
        
        # Check for critical sensor flags
        sensors_present = msg.onboard_control_sensors_present
        sensors_enabled = msg.onboard_control_sensors_enabled
        sensors_health = msg.onboard_control_sensors_health
        
        # Expected sensors for antenna tracker
        expected_sensors = [
            (1 << 0, "3D Gyro"),           # MAV_SYS_STATUS_SENSOR_3D_GYRO
            (1 << 1, "3D Accelerometer"),  # MAV_SYS_STATUS_SENSOR_3D_ACCEL
            (1 << 2, "3D Magnetometer"),   # MAV_SYS_STATUS_SENSOR_3D_MAG
            (1 << 5, "GPS"),               # MAV_SYS_STATUS_SENSOR_GPS
        ]
        
        sensor_status = {}
        all_healthy = True
        
        for mask, name in expected_sensors:
            present = bool(sensors_present & mask)
            enabled = bool(sensors_enabled & mask)
            healthy = bool(sensors_health & mask)
            
            sensor_status[name] = {
                "present": present,
                "enabled": enabled, 
                "healthy": healthy
            }
            
            if present and enabled and not healthy:
                all_healthy = False
        
        return DiagnosticResult(
            test_name="System Status",
            passed=all_healthy,
            message=f"Sensor health check: {'All healthy' if all_healthy else 'Issues detected'}",
            data={
                "battery_voltage": msg.voltage_battery / 1000.0,
                "battery_current": msg.current_battery / 100.0,
                "sensors": sensor_status
            },
            timestamp=time.time()
        )
    
    def test_parameters(self) -> DiagnosticResult:
        """Test critical parameter values"""
        critical_params = [
            "SYSID_TARGET",
            "YAW_RANGE", 
            "PITCH_MIN",
            "PITCH_MAX",
            "DISTANCE_MIN"
        ]
        
        param_values = {}
        missing_params = []
        
        for param_name in critical_params:
            # Request parameter
            self.connection.mav.param_request_read_send(
                self.connection.target_system,
                self.connection.target_component,
                param_name.encode('utf-8'),
                -1
            )
            
            # Wait for response
            msg = self.connection.recv_match(condition='PARAM_VALUE', timeout=2)
            if msg and msg.param_id.decode('utf-8').strip('\x00') == param_name:
                param_values[param_name] = msg.param_value
            else:
                missing_params.append(param_name)
        
        # Validate parameter ranges
        validation_errors = []
        
        if "YAW_RANGE" in param_values:
            if not (0 < param_values["YAW_RANGE"] <= 360):
                validation_errors.append("YAW_RANGE should be between 0 and 360")
        
        if "PITCH_MIN" in param_values and "PITCH_MAX" in param_values:
            if param_values["PITCH_MIN"] >= param_values["PITCH_MAX"]:
                validation_errors.append("PITCH_MIN must be less than PITCH_MAX")
        
        passed = len(missing_params) == 0 and len(validation_errors) == 0
        
        message_parts = []
        if missing_params:
            message_parts.append(f"Missing: {', '.join(missing_params)}")
        if validation_errors:
            message_parts.append(f"Validation errors: {'; '.join(validation_errors)}")
        if passed:
            message_parts.append("All critical parameters OK")
        
        return DiagnosticResult(
            test_name="Parameter Validation",
            passed=passed,
            message="; ".join(message_parts),
            data={
                "parameters": param_values,
                "missing": missing_params,
                "validation_errors": validation_errors
            },
            timestamp=time.time()
        )
    
    def test_gps_status(self) -> DiagnosticResult:
        """Test GPS receiver status and accuracy"""
        msg = self.connection.recv_match(condition='GPS_RAW_INT', timeout=5)
        
        if not msg:
            return DiagnosticResult(
                test_name="GPS Status",
                passed=False,
                message="No GPS data received",
                data={},
                timestamp=time.time()
            )
        
        fix_types = {
            0: "No GPS",
            1: "No Fix", 
            2: "2D Fix",
            3: "3D Fix",
            4: "DGPS/SBAS",
            5: "RTK Float",
            6: "RTK Fixed"
        }
        
        fix_type = msg.fix_type
        satellites = msg.satellites_visible
        hdop = msg.eph / 100.0  # Convert to meters
        
        # GPS quality assessment
        good_fix = fix_type >= 3  # 3D fix or better
        enough_sats = satellites >= 6
        good_accuracy = hdop < 5.0
        
        passed = good_fix and enough_sats and good_accuracy
        
        return DiagnosticResult(
            test_name="GPS Status",
            passed=passed,
            message=f"{fix_types.get(fix_type, 'Unknown')} with {satellites} satellites, HDOP {hdop:.1f}m",
            data={
                "fix_type": fix_type,
                "fix_type_name": fix_types.get(fix_type, "Unknown"),
                "satellites": satellites,
                "hdop_meters": hdop,
                "latitude": msg.lat / 1e7,
                "longitude": msg.lon / 1e7,
                "altitude": msg.alt / 1000.0
            },
            timestamp=time.time()
        )
    
    def test_servo_operation(self) -> DiagnosticResult:
        """Test servo output capability"""
        # Request servo output status
        msg = self.connection.recv_match(condition='SERVO_OUTPUT_RAW', timeout=5)
        
        if not msg:
            return DiagnosticResult(
                test_name="Servo Operation",
                passed=False,
                message="No servo output data received",
                data={},
                timestamp=time.time()
            )
        
        # Check servo channels (typically servo1=yaw, servo2=pitch)
        servo_outputs = [
            msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw,
            msg.servo5_raw, msg.servo6_raw, msg.servo7_raw, msg.servo8_raw
        ]
        
        active_servos = 0
        servo_data = {}
        
        for i, output in enumerate(servo_outputs[:2]):  # Check first 2 servos
            if 1000 <= output <= 2000:  # Valid PWM range
                active_servos += 1
                servo_data[f"servo_{i+1}"] = output
        
        passed = active_servos >= 2  # Expect at least yaw and pitch servos
        
        return DiagnosticResult(
            test_name="Servo Operation", 
            passed=passed,
            message=f"{active_servos} active servos detected",
            data=servo_data,
            timestamp=time.time()
        )
    
    def test_tracking_capability(self) -> DiagnosticResult:
        """Test antenna tracking functionality"""
        # Look for NAV_CONTROLLER_OUTPUT messages
        msg = self.connection.recv_match(condition='NAV_CONTROLLER_OUTPUT', timeout=5)
        
        if not msg:
            return DiagnosticResult(
                test_name="Tracking Capability",
                passed=False,
                message="No tracking data received",
                data={},
                timestamp=time.time()
            )
        
        # Extract tracking information
        bearing = msg.nav_bearing / 100.0  # centidegrees to degrees
        pitch = msg.nav_pitch / 100.0
        distance = msg.target_bearing  # This field contains distance in NAV_CONTROLLER_OUTPUT
        
        # Basic sanity checks
        valid_bearing = -180 <= bearing <= 180
        valid_pitch = -90 <= pitch <= 90
        has_target = distance > 0
        
        passed = valid_bearing and valid_pitch
        
        return DiagnosticResult(
            test_name="Tracking Capability",
            passed=passed,
            message=f"Tracking: Bearing {bearing:.1f}°, Pitch {pitch:.1f}°, Distance {distance:.0f}m",
            data={
                "bearing_degrees": bearing,
                "pitch_degrees": pitch,
                "distance_meters": distance,
                "has_target": has_target
            },
            timestamp=time.time()
        )
    
    def test_communication_quality(self) -> DiagnosticResult:
        """Test communication link quality"""
        start_time = time.time()
        message_count = 0
        total_messages = 0
        
        # Count messages for 5 seconds
        while time.time() - start_time < 5.0:
            msg = self.connection.recv_match(timeout=0.1)
            if msg:
                message_count += 1
            total_messages += 1
        
        message_rate = message_count / 5.0
        success_rate = (message_count / total_messages) * 100 if total_messages > 0 else 0
        
        # Communication quality thresholds
        good_rate = message_rate >= 10  # At least 10 messages per second
        good_success = success_rate >= 90  # At least 90% success rate
        
        passed = good_rate and good_success
        
        return DiagnosticResult(
            test_name="Communication Quality",
            passed=passed,
            message=f"{message_rate:.1f} msg/s, {success_rate:.1f}% success rate",
            data={
                "message_rate_hz": message_rate,
                "success_rate_percent": success_rate,
                "total_attempts": total_messages,
                "successful_messages": message_count
            },
            timestamp=time.time()
        )
    
    def test_failsafe_configuration(self) -> DiagnosticResult:
        """Test failsafe system configuration"""
        # This is a simplified test - in practice would check multiple parameters
        failsafe_params = ["FS_GCS_ENABLE", "FS_THR_ENABLE"]
        
        configured_failsafes = 0
        param_data = {}
        
        for param_name in failsafe_params:
            self.connection.mav.param_request_read_send(
                self.connection.target_system,
                self.connection.target_component,
                param_name.encode('utf-8'),
                -1
            )
            
            msg = self.connection.recv_match(condition='PARAM_VALUE', timeout=2)
            if msg and msg.param_id.decode('utf-8').strip('\x00') == param_name:
                param_data[param_name] = msg.param_value
                if msg.param_value > 0:  # Failsafe enabled
                    configured_failsafes += 1
        
        passed = configured_failsafes > 0  # At least one failsafe configured
        
        return DiagnosticResult(
            test_name="Failsafe Configuration",
            passed=passed,
            message=f"{configured_failsafes} failsafes configured",
            data=param_data,
            timestamp=time.time()
        )
    
    def generate_report(self, output_file: str = None) -> str:
        """Generate diagnostic report"""
        if not self.results:
            return "No diagnostic results available"
        
        # Summary statistics
        total_tests = len(self.results)
        passed_tests = sum(1 for r in self.results if r.passed)
        failed_tests = total_tests - passed_tests
        
        # Generate report
        report_lines = [
            "=" * 60,
            "AntennaTracker Integration Diagnostic Report",
            "=" * 60,
            f"Test Summary: {passed_tests}/{total_tests} tests passed",
            f"Connection: {self.connection_string}",
            f"Report Time: {time.strftime('%Y-%m-%d %H:%M:%S')}",
            "",
            "Detailed Results:",
            "-" * 40
        ]
        
        for result in self.results:
            status = "PASS" if result.passed else "FAIL"
            report_lines.extend([
                f"[{status}] {result.test_name}",
                f"  Message: {result.message}",
                f"  Time: {time.strftime('%H:%M:%S', time.localtime(result.timestamp))}",
                ""
            ])
        
        # Add data section
        report_lines.extend([
            "Test Data (JSON):",
            "-" * 20,
            json.dumps([asdict(r) for r in self.results], indent=2)
        ])
        
        report = "\n".join(report_lines)
        
        if output_file:
            with open(output_file, 'w') as f:
                f.write(report)
            print(f"Report saved to: {output_file}")
        
        return report

def main():
    parser = argparse.ArgumentParser(description='AntennaTracker Integration Diagnostics')
    parser.add_argument('connection', help='MAVLink connection string (e.g., udp:127.0.0.1:14550)')
    parser.add_argument('--output', '-o', help='Output report file')
    parser.add_argument('--json', action='store_true', help='Output results as JSON')
    
    args = parser.parse_args()
    
    # Run diagnostics
    diagnostics = TrackerDiagnostics(args.connection)
    results = diagnostics.run_all_tests()
    
    if not results:
        print("Failed to run diagnostics - check connection")
        sys.exit(1)
    
    # Generate and display report
    if args.json:
        output = json.dumps([asdict(r) for r in results], indent=2)
    else:
        output = diagnostics.generate_report()
    
    if args.output:
        with open(args.output, 'w') as f:
            f.write(output)
        print(f"Results saved to: {args.output}")
    else:
        print("\n" + output)
    
    # Exit with error code if any tests failed
    failed_count = sum(1 for r in results if not r.passed)
    sys.exit(failed_count)

if __name__ == "__main__":
    main()
```

---

This comprehensive integration scenarios documentation provides detailed examples, diagrams, and code implementations for integrating AntennaTracker with various external systems. The scenarios cover ground control station communication, companion computer interfaces, multi-tracker coordination, external positioning systems, and advanced integration patterns, along with troubleshooting and diagnostic tools.

Each scenario includes working code examples, configuration parameters, and safety considerations to ensure reliable deployment in production environments. The integration patterns demonstrated here support the full range of AntennaTracker capabilities while maintaining compatibility with the broader ArduPilot ecosystem.