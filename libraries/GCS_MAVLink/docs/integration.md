# GCS_MAVLink Integration Guide

## Overview

The GCS_MAVLink library provides comprehensive Ground Control Station integration for ArduPilot, implementing the MAVLink 2.0 protocol for bidirectional communication between the autopilot and external systems. This guide provides practical examples and step-by-step instructions for integrating ground control stations, companion computers, and multi-channel communication systems.

**Key Features:**
- MAVLink 2.0 protocol with message signing support
- Multi-channel communication with automatic routing
- Parameter synchronization and mission planning
- File transfer (FTP) over MAVLink
- Integration with popular ground control station software
- Companion computer support with DDS/ROS2 bridging
- Redundant communication link configuration

## Table of Contents

1. [Basic Ground Control Station Setup](#basic-ground-control-station-setup)
2. [Companion Computer Integration](#companion-computer-integration)
3. [Multi-Channel Configuration](#multi-channel-configuration)
4. [Message Routing and Forwarding](#message-routing-and-forwarding)
5. [Radio Modem Configuration](#radio-modem-configuration)
6. [Popular GCS Integration](#popular-gcs-integration)
7. [Performance Tuning](#performance-tuning)
8. [Troubleshooting](#troubleshooting)
9. [Code Examples](#code-examples)

## Basic Ground Control Station Setup

### 1. Hardware Connection

**Serial Connection Example:**
```cpp
// Configuration in GCS_MAVLink initialization
// Channel 0: Primary telemetry link
// SERIAL1_PROTOCOL = 2 (MAVLink2)
// SERIAL1_BAUD = 57600

void setup_basic_gcs() {
    // Initialize GCS communication
    gcs().init();
    gcs().setup_console();
    
    // Enable MAVLink2 signing for security
    // Set SERIAL1_OPTIONS = 0 for standard operation
    // or SERIAL1_OPTIONS = 1 for inverted signals
}
```

**Parameter Configuration:**
```
SERIAL1_PROTOCOL = 2    # MAVLink2 protocol
SERIAL1_BAUD = 57600    # Standard telemetry baud rate
SYSID_THISMAV = 1       # Vehicle system ID
SYSID_MYGCS = 255       # Ground control station ID
```

### 2. Stream Rate Configuration

Configure telemetry stream rates based on link bandwidth:

```cpp
/**
 * @brief Configure telemetry stream rates for optimal bandwidth usage
 * 
 * Stream rates are configured per channel and message type:
 * - RAW_SENSORS: IMU, GPS, barometer data
 * - EXT_STAT: Extended status information
 * - RC_CHAN: RC channel inputs
 * - POSITION: Position and navigation data
 * - EXTRA1: Attitude and motor outputs
 * - EXTRA2: VFR_HUD and mission data
 * - EXTRA3: AHRS, hardware status
 * - PARAMS: Parameter values
 */

// High-bandwidth link configuration (115200 baud)
SR1_RAW_SENS = 2        # 2 Hz raw sensor data
SR1_EXT_STAT = 2        # 2 Hz extended status
SR1_RC_CHAN = 2         # 2 Hz RC channel data
SR1_POSITION = 3        # 3 Hz position updates
SR1_EXTRA1 = 4          # 4 Hz attitude data
SR1_EXTRA2 = 4          # 4 Hz HUD data
SR1_EXTRA3 = 2          # 2 Hz AHRS data

// Low-bandwidth link configuration (57600 baud)
SR1_RAW_SENS = 1        # 1 Hz raw sensor data
SR1_EXT_STAT = 1        # 1 Hz extended status
SR1_RC_CHAN = 1         # 1 Hz RC channel data
SR1_POSITION = 2        # 2 Hz position updates
SR1_EXTRA1 = 2          # 2 Hz attitude data
SR1_EXTRA2 = 1          # 1 Hz HUD data
SR1_EXTRA3 = 1          # 1 Hz AHRS data
```

### 3. Message Priority and Flow Control

The GCS_MAVLink system implements adaptive message prioritization:

```cpp
/**
 * @brief Message priority system for bandwidth management
 * 
 * Messages are categorized by priority:
 * - Critical: Heartbeat, system status, safety alerts
 * - High: Attitude, position, navigation data
 * - Normal: Sensor readings, RC inputs
 * - Low: Parameters, diagnostics, debug info
 * 
 * @warning Critical messages always have transmission priority
 */

// Example message priority handling from GCS_Common.cpp
void GCS_MAVLINK::update_send() {
    // Check available bandwidth
    uint16_t txspace = txspace();
    
    // Always send critical messages first
    if (pending_critical_message) {
        send_critical_message();
    }
    
    // Adaptive rate limiting based on link capacity
    if (txspace > MINIMUM_BUFFER_SPACE) {
        send_queued_parameters();
        send_telemetry_streams();
    }
}
```

## Companion Computer Integration

### 1. MAVLink Integration

**Basic MAVLink Setup:**

```cpp
/**
 * @brief Setup MAVLink communication with companion computer
 * 
 * This configuration enables bidirectional communication between
 * ArduPilot and a companion computer running high-level autonomy
 * 
 * @param uart_port UART port for companion computer
 * @param baud_rate Communication baud rate (typically 921600)
 */

// Parameter configuration for companion computer
SERIAL2_PROTOCOL = 2    # MAVLink2 for companion computer
SERIAL2_BAUD = 921600   # High-speed communication
SERIAL2_OPTIONS = 0     # Standard UART configuration

// Enable companion computer features
BRD_SER1_RTSCTS = 2     # Hardware flow control
LOG_BACKEND_TYPE = 1    # Enable logging
```

**C++ Integration Example:**

```cpp
#include <GCS_MAVLink/GCS.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

/**
 * @brief Companion computer command handler
 * 
 * Processes high-level commands from companion computer
 * and translates them into ArduPilot actions
 */
class CompanionInterface {
private:
    GCS_MAVLINK* _companion_link;
    
public:
    void init(uint8_t chan) {
        _companion_link = gcs().chan(chan);
    }
    
    /**
     * @brief Handle companion computer commands
     * @param msg Incoming MAVLink message
     * @return true if message was processed
     */
    bool handle_companion_message(const mavlink_message_t& msg) {
        switch (msg.msgid) {
        case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
            return handle_position_target(msg);
            
        case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
            return handle_attitude_target(msg);
            
        case MAVLINK_MSG_ID_COMMAND_LONG:
            return handle_command_long(msg);
            
        default:
            return false;
        }
    }
    
private:
    bool handle_position_target(const mavlink_message_t& msg) {
        mavlink_set_position_target_local_ned_t packet;
        mavlink_msg_set_position_target_local_ned_decode(&msg, &packet);
        
        // Validate target system/component
        if (packet.target_system != mavlink_system.sysid) {
            return false;
        }
        
        // Process position target with safety checks
        if (packet.type_mask & POSITION_TARGET_TYPEMASK_X_IGNORE) {
            // Position control mode
            return set_position_target(packet.x, packet.y, packet.z);
        }
        
        return true;
    }
};
```

### 2. DDS/ROS2 Integration

**DDS-XRCE Client Setup:**

```cpp
/**
 * @brief Configure DDS-XRCE client for ROS2 integration
 * 
 * Enables communication with ROS2 ecosystem through
 * Micro-XRCE-DDS protocol over serial or UDP
 */

// DDS configuration parameters
DDS_ENABLE = 1          # Enable DDS support
DDS_PORT = 14560        # UDP port for DDS communication
DDS_IP = 192.168.1.100  # Companion computer IP address

// Serial DDS configuration alternative
SERIAL3_PROTOCOL = 45   # DDS protocol
SERIAL3_BAUD = 921600   # High-speed DDS communication
```

**ROS2 Node Integration Example:**

```python
#!/usr/bin/env python3
"""
Example ROS2 node for ArduPilot integration using DDS bridge
Demonstrates bidirectional communication patterns
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import NavSatFix, Imu
from ardupilot_msgs.msg import GlobalPosition

class ArduPilotBridge(Node):
    def __init__(self):
        super().__init__('ardupilot_bridge')
        
        # Publishers for ArduPilot data
        self.pos_pub = self.create_publisher(
            PoseStamped, 
            '/ardupilot/pose', 
            10
        )
        
        self.gps_pub = self.create_publisher(
            NavSatFix, 
            '/ardupilot/gps', 
            10
        )
        
        # Subscribers for high-level commands
        self.cmd_sub = self.create_subscription(
            TwistStamped,
            '/cmd_vel',
            self.velocity_callback,
            10
        )
        
        # ArduPilot DDS subscriptions
        self.ap_pos_sub = self.create_subscription(
            GlobalPosition,
            '/ap/global_position',
            self.ardupilot_position_callback,
            10
        )
    
    def velocity_callback(self, msg):
        """Handle velocity commands from ROS2 navigation stack"""
        # Convert ROS2 velocity to ArduPilot format
        # Send via DDS to ArduPilot
        self.get_logger().info(f'Received velocity command: {msg}')
    
    def ardupilot_position_callback(self, msg):
        """Process position updates from ArduPilot"""
        # Convert to ROS2 standard message format
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'map'
        
        # Populate pose from ArduPilot data
        pose_msg.pose.position.x = msg.x
        pose_msg.pose.position.y = msg.y
        pose_msg.pose.position.z = msg.z
        
        self.pos_pub.publish(pose_msg)

def main():
    rclpy.init()
    bridge = ArduPilotBridge()
    rclpy.spin(bridge)
    bridge.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

## Multi-Channel Configuration

### 1. Redundant Communication Links

Configure multiple communication channels for redundancy:

```cpp
/**
 * @brief Multi-channel configuration for redundant communication
 * 
 * Primary: UART1 - Main telemetry radio
 * Secondary: UART2 - Backup/companion computer
 * Tertiary: USB - Ground support equipment
 * 
 * @warning Ensure different baud rates to prevent interference
 */

// Primary telemetry radio (900MHz)
SERIAL1_PROTOCOL = 2    # MAVLink2
SERIAL1_BAUD = 57600    # Long-range radio
SERIAL1_OPTIONS = 0     # Standard configuration

// Secondary telemetry radio (2.4GHz)
SERIAL2_PROTOCOL = 2    # MAVLink2
SERIAL2_BAUD = 115200   # Short-range, high bandwidth
SERIAL2_OPTIONS = 0     # Standard configuration

// Companion computer interface
SERIAL3_PROTOCOL = 2    # MAVLink2
SERIAL3_BAUD = 921600   # Local high-speed link
SERIAL3_OPTIONS = 0     # Standard configuration
```

### 2. Message Routing Between Channels

The MAVLink routing system automatically forwards messages between channels:

```cpp
/**
 * @brief Message routing implementation from MAVLink_routing.cpp
 * 
 * Routes messages between channels based on system/component ID
 * and implements intelligent forwarding rules
 */

bool MAVLink_routing::check_and_forward(GCS_MAVLINK &in_link, 
                                        const mavlink_message_t &msg) {
    
    // Learn route for new senders
    learn_route(in_link, msg);
    
    // Extract target system/component IDs
    int16_t target_system = -1;
    int16_t target_component = -1;
    get_targets(msg, target_system, target_component);
    
    // Local processing rules
    bool process_locally = false;
    
    // Rule 1a,1b: No target or broadcast (target_system = 0)
    if (target_system <= 0) {
        process_locally = true;
    }
    
    // Rule 1c,1d: Message for this system
    if (target_system == mavlink_system.sysid) {
        if (target_component <= 0 || 
            target_component == mavlink_system.compid) {
            process_locally = true;
        }
    }
    
    // Forward to other channels if appropriate
    if (target_system != mavlink_system.sysid) {
        forward_to_channels(msg, in_link);
    }
    
    return process_locally;
}

/**
 * @brief Forward message to appropriate channels
 * @param msg Message to forward
 * @param in_link Source channel (excluded from forwarding)
 */
void MAVLink_routing::forward_to_channels(const mavlink_message_t& msg,
                                         GCS_MAVLINK& in_link) {
    
    for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
        GCS_MAVLINK* chan = gcs().chan(i);
        
        // Skip source channel and inactive channels
        if (chan == &in_link || !chan->is_active()) {
            continue;
        }
        
        // Check if target route exists on this channel
        if (should_forward_to_channel(msg, i)) {
            chan->send_message(msg);
        }
    }
}
```

### 3. Channel Priority and Load Balancing

```cpp
/**
 * @brief Implement channel priority for critical messages
 * 
 * Critical messages (heartbeat, safety alerts) use primary channel
 * Normal telemetry can use any available channel
 */

class ChannelManager {
private:
    struct ChannelInfo {
        GCS_MAVLINK* channel;
        uint8_t priority;
        uint32_t bandwidth_bps;
        uint32_t current_load;
    };
    
    ChannelInfo channels[MAVLINK_COMM_NUM_BUFFERS];
    
public:
    /**
     * @brief Select optimal channel for message transmission
     * @param msg_priority Message priority level
     * @return Best available channel
     */
    GCS_MAVLINK* select_channel(uint8_t msg_priority) {
        // Critical messages always use primary channel
        if (msg_priority >= PRIORITY_CRITICAL) {
            return channels[0].channel;
        }
        
        // Load balance normal messages across available channels
        uint8_t best_channel = 0;
        uint32_t lowest_load = UINT32_MAX;
        
        for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
            if (channels[i].channel->is_active() && 
                channels[i].current_load < lowest_load) {
                best_channel = i;
                lowest_load = channels[i].current_load;
            }
        }
        
        return channels[best_channel].channel;
    }
};
```

## Message Routing and Forwarding

### 1. Routing Table Management

The routing system learns and maintains a table of known MAVLink endpoints:

```cpp
/**
 * @brief Routing table implementation details
 * 
 * Maximum 20 routes stored in routing table
 * Each route contains: system_id, component_id, channel, mavlink_type
 */

// From MAVLink_routing.h
#define MAVLINK_MAX_ROUTES 20

struct route {
    uint8_t sysid;           // Target system ID
    uint8_t compid;          // Target component ID  
    mavlink_channel_t channel; // Communication channel
    uint8_t mavtype;         // MAVLink system type
};

/**
 * @brief Learn new route from incoming message
 * @param link Source communication link
 * @param msg Incoming MAVLink message
 */
void MAVLink_routing::learn_route(GCS_MAVLINK &link, 
                                 const mavlink_message_t &msg) {
    
    // Ignore broadcast messages (sysid = 0)
    if (msg.sysid == 0) {
        return;
    }
    
    // Don't learn routes for our own messages
    if (msg.sysid == mavlink_system.sysid) {
        return;
    }
    
    // Check if route already exists
    for (uint8_t i = 0; i < num_routes; i++) {
        if (routes[i].sysid == msg.sysid && 
            routes[i].compid == msg.compid) {
            // Update existing route
            routes[i].channel = link.get_chan();
            return;
        }
    }
    
    // Add new route if table not full
    if (num_routes < MAVLINK_MAX_ROUTES) {
        routes[num_routes].sysid = msg.sysid;
        routes[num_routes].compid = msg.compid;
        routes[num_routes].channel = link.get_chan();
        routes[num_routes].mavtype = 0; // Updated from heartbeat
        num_routes++;
    }
}
```

### 2. Message Filtering and Processing

```cpp
/**
 * @brief Example message filtering for specific applications
 * 
 * Demonstrates how to filter and process specific message types
 * for companion computer or specialized applications
 */

class MessageFilter {
private:
    bool _filter_enabled;
    uint32_t _allowed_messages[8]; // Bitmask for message IDs
    
public:
    MessageFilter() : _filter_enabled(false) {
        // Initialize allowed message bitmask
        memset(_allowed_messages, 0, sizeof(_allowed_messages));
    }
    
    /**
     * @brief Enable filtering for specific message types
     * @param msg_id MAVLink message ID to allow
     */
    void allow_message(uint32_t msg_id) {
        if (msg_id < 256) {
            uint8_t byte_idx = msg_id / 32;
            uint8_t bit_idx = msg_id % 32;
            _allowed_messages[byte_idx] |= (1U << bit_idx);
        }
        _filter_enabled = true;
    }
    
    /**
     * @brief Check if message should be processed
     * @param msg_id MAVLink message ID
     * @return true if message is allowed
     */
    bool is_message_allowed(uint32_t msg_id) {
        if (!_filter_enabled) {
            return true; // No filtering enabled
        }
        
        if (msg_id >= 256) {
            return false; // Extended message IDs not supported
        }
        
        uint8_t byte_idx = msg_id / 32;
        uint8_t bit_idx = msg_id % 32;
        return (_allowed_messages[byte_idx] & (1U << bit_idx)) != 0;
    }
};

// Usage example for companion computer
void setup_companion_filter() {
    MessageFilter filter;
    
    // Allow only essential messages for companion computer
    filter.allow_message(MAVLINK_MSG_ID_HEARTBEAT);
    filter.allow_message(MAVLINK_MSG_ID_GLOBAL_POSITION_INT);
    filter.allow_message(MAVLINK_MSG_ID_ATTITUDE);
    filter.allow_message(MAVLINK_MSG_ID_LOCAL_POSITION_NED);
    filter.allow_message(MAVLINK_MSG_ID_GPS_RAW_INT);
    filter.allow_message(MAVLINK_MSG_ID_SYS_STATUS);
}
```

## Radio Modem Configuration

### 1. SiK Radio Configuration

**Basic SiK Radio Setup:**

```cpp
/**
 * @brief SiK radio modem configuration for long-range telemetry
 * 
 * Optimized settings for 915MHz SiK radios in different environments
 */

// Long-range configuration (up to 40km)
// Ground radio settings via AT commands:
// ATI5 - Show radio parameters
// ATS1=57 - Set baud rate to 57600
// ATS2=64 - Set air data rate to 64kbps  
// ATS3=25 - Set transmit power to 25dBm (max)
// ATS4=1 - Enable error correction
// ATS5=1 - Enable Manchester encoding
// ATS15=1 - Enable LBT (Listen Before Talk)

// ArduPilot configuration
SERIAL1_PROTOCOL = 2    # MAVLink2
SERIAL1_BAUD = 57600    # Match radio baud rate
SERIAL1_OPTIONS = 0     # Standard UART

// Stream rates for long-range (low bandwidth)
SR1_RAW_SENS = 1        # 1 Hz sensor data
SR1_EXT_STAT = 1        # 1 Hz extended status  
SR1_RC_CHAN = 2         # 2 Hz RC channels
SR1_POSITION = 2        # 2 Hz position
SR1_EXTRA1 = 4          # 4 Hz attitude (critical for FPV)
SR1_EXTRA2 = 2          # 2 Hz HUD data
SR1_EXTRA3 = 1          # 1 Hz AHRS data
```

### 2. Link Quality Optimization

```cpp
/**
 * @brief Monitor and optimize radio link quality
 * 
 * Implements adaptive transmission based on link conditions
 */

class LinkQualityManager {
private:
    struct LinkStats {
        uint8_t rssi;           // Received Signal Strength
        uint8_t noise;          // Background noise level
        uint8_t rxerrors;       // Receive error count
        uint8_t fixed;          // Fixed error count
        uint16_t txbuf;         // Transmit buffer usage
        uint32_t last_update;   // Last statistics update
    };
    
    LinkStats _stats;
    bool _adaptive_rates;
    
public:
    LinkQualityManager() : _adaptive_rates(true) {
        memset(&_stats, 0, sizeof(_stats));
    }
    
    /**
     * @brief Update link statistics from radio status
     * @param rssi Received signal strength indicator
     * @param noise Background noise level
     * @param rxerrors Receive error count
     * @param fixed Fixed error count  
     * @param txbuf Transmit buffer usage percentage
     */
    void update_link_stats(uint8_t rssi, uint8_t noise, 
                          uint8_t rxerrors, uint8_t fixed, 
                          uint16_t txbuf) {
        _stats.rssi = rssi;
        _stats.noise = noise;
        _stats.rxerrors = rxerrors;
        _stats.fixed = fixed;
        _stats.txbuf = txbuf;
        _stats.last_update = AP_HAL::millis();
        
        // Adapt transmission rates based on link quality
        if (_adaptive_rates) {
            adapt_transmission_rates();
        }
    }
    
private:
    void adapt_transmission_rates() {
        uint8_t link_quality = calculate_link_quality();
        
        if (link_quality < 30) {
            // Poor link: reduce non-essential traffic
            reduce_telemetry_rates(50); // 50% reduction
        } else if (link_quality < 60) {
            // Marginal link: moderate reduction
            reduce_telemetry_rates(25); // 25% reduction
        } else {
            // Good link: normal rates
            restore_telemetry_rates();
        }
    }
    
    uint8_t calculate_link_quality() {
        // Simple link quality calculation
        // Range: 0-100, higher is better
        uint8_t signal_quality = (_stats.rssi > _stats.noise) ? 
                                (_stats.rssi - _stats.noise) : 0;
        
        // Penalize for errors
        uint8_t error_penalty = MIN(_stats.rxerrors, 50);
        
        return MAX(0, MIN(100, signal_quality - error_penalty));
    }
};
```

### 3. Frequency Management

```cpp
/**
 * @brief Frequency hopping and interference mitigation
 * 
 * For radios supporting frequency agility
 */

// SiK radio frequency hopping configuration
// ATS6=1 - Enable frequency hopping
// ATS7=5 - Set hop channels (5 frequencies)
// ATS8=2400000 - Set minimum frequency (kHz)
// ATS9=2480000 - Set maximum frequency (kHz)
// ATS10=1 - Enable adaptive power control

// ArduPilot configuration for frequency management
#define RADIO_FREQ_MIN 915000000  // 915 MHz
#define RADIO_FREQ_MAX 928000000  // 928 MHz
#define RADIO_CHANNELS 50         // Number of hop channels

struct FrequencyPlan {
    uint32_t frequency;       // Frequency in Hz
    uint8_t power_level;      // Transmit power (0-20 dBm)
    uint8_t interference;     // Interference level (0-100)
};

/**
 * @brief Select optimal frequency channel
 * @return Best frequency channel number
 */
uint8_t select_optimal_channel() {
    static FrequencyPlan channels[RADIO_CHANNELS];
    static bool initialized = false;
    
    if (!initialized) {
        // Initialize frequency plan
        for (uint8_t i = 0; i < RADIO_CHANNELS; i++) {
            channels[i].frequency = RADIO_FREQ_MIN + 
                                   (i * (RADIO_FREQ_MAX - RADIO_FREQ_MIN) / RADIO_CHANNELS);
            channels[i].power_level = 20; // Start with max power
            channels[i].interference = 0; // No interference detected
        }
        initialized = true;
    }
    
    // Find channel with lowest interference
    uint8_t best_channel = 0;
    uint8_t lowest_interference = 255;
    
    for (uint8_t i = 0; i < RADIO_CHANNELS; i++) {
        if (channels[i].interference < lowest_interference) {
            lowest_interference = channels[i].interference;
            best_channel = i;
        }
    }
    
    return best_channel;
}
```

## Popular GCS Integration

### 1. Mission Planner Integration

**Connection Setup:**

```cpp
/**
 * @brief Mission Planner specific configuration
 * 
 * Optimized settings for Mission Planner compatibility
 */

// Recommended parameters for Mission Planner
SERIAL1_PROTOCOL = 2    # MAVLink2 (required)
SERIAL1_BAUD = 115200   # High-speed for parameter loading
BRD_SER1_RTSCTS = 0     # Disable flow control for USB
LOG_BACKEND_TYPE = 1    # Enable onboard logging

// Mission Planner specific stream rates
SR1_RAW_SENS = 2        # Raw sensor data for sensor view
SR1_EXT_STAT = 2        # Extended status for health monitoring
SR1_RC_CHAN = 5         # RC channels for input monitoring
SR1_POSITION = 3        # Position for map display
SR1_EXTRA1 = 10         # Attitude for artificial horizon
SR1_EXTRA2 = 10         # VFR HUD data
SR1_EXTRA3 = 3          # AHRS data for sensor status

// Enable specific features for Mission Planner
BRD_RTC_TYPES = 1       # RTC support for log timestamps
LOG_FILE_DSRMROT = 1    # Disable logging rotation
ARMING_CHECK = 1        # Enable all arming checks
```

**Custom Mission Planner Commands:**

```cpp
/**
 * @brief Handle Mission Planner specific commands
 * 
 * Implements custom commands used by Mission Planner
 */

MAV_RESULT handle_mission_planner_command(const mavlink_command_long_t& cmd) {
    switch (cmd.command) {
    case MAV_CMD_PREFLIGHT_CALIBRATION:
        // Handle sensor calibration requests
        return handle_calibration_command(cmd);
        
    case MAV_CMD_PREFLIGHT_STORAGE:
        // Handle parameter save/load/reset
        return handle_storage_command(cmd);
        
    case MAV_CMD_START_RX_PAIR:
        // Handle RC receiver pairing
        return handle_rx_pair_command(cmd);
        
    case MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
        // Send autopilot capabilities
        send_autopilot_capabilities();
        return MAV_RESULT_ACCEPTED;
        
    default:
        return MAV_RESULT_UNSUPPORTED;
    }
}

/**
 * @brief Send autopilot capabilities to Mission Planner
 */
void send_autopilot_capabilities() {
    mavlink_autopilot_version_t version = {};
    
    // Fill capability flags
    version.capabilities = 
        MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT |
        MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT |
        MAV_PROTOCOL_CAPABILITY_MISSION_INT |
        MAV_PROTOCOL_CAPABILITY_COMMAND_INT |
        MAV_PROTOCOL_CAPABILITY_FILE_TRANSFER_PROTOCOL |
        MAV_PROTOCOL_CAPABILITY_MAVLINK2;
    
    // Set firmware version information
    version.flight_sw_version = get_firmware_version();
    version.middleware_sw_version = 0;
    version.os_sw_version = 0;
    version.board_version = get_board_version();
    
    // Send capability message
    mavlink_msg_autopilot_version_send_struct(chan, &version);
}
```

### 2. QGroundControl Integration

**QGC Specific Configuration:**

```cpp
/**
 * @brief QGroundControl optimized settings
 * 
 * Configuration for optimal QGC experience
 */

// QGroundControl prefers these settings
SERIAL1_PROTOCOL = 2    # MAVLink2
SERIAL1_BAUD = 57600    # Standard baud rate
SR1_RAW_SENS = 1        # Reduced sensor data
SR1_EXT_STAT = 2        # Status information
SR1_RC_CHAN = 2         # RC channel monitoring
SR1_POSITION = 3        # Position updates
SR1_EXTRA1 = 4          # Attitude for display
SR1_EXTRA2 = 3          # HUD information
SR1_EXTRA3 = 2          # AHRS data

// Enable QGC specific features
COMPASS_CAL_FIT = 16.0  # Compass calibration tolerance
GPS_TYPE = 1            # Auto-detect GPS
INS_GYR_CAL = 1         # Gyro calibration on startup
```

### 3. APM Planner 2 Support

```cpp
/**
 * @brief APM Planner 2 compatibility settings
 * 
 * Maintains compatibility with legacy APM Planner 2
 */

// Legacy compatibility settings
SERIAL1_PROTOCOL = 1    # MAVLink1 for compatibility
SERIAL1_BAUD = 57600    # Standard rate
SR1_RAW_SENS = 2        # Raw sensors
SR1_EXT_STAT = 1        # Extended status
SR1_RC_CHAN = 2         # RC channels
SR1_POSITION = 2        # Position
SR1_EXTRA1 = 4          # Attitude
SR1_EXTRA2 = 2          # HUD
SR1_EXTRA3 = 1          # AHRS

// Disable features not supported by APM Planner 2
MAV_TYPE = 2            # Quadrotor type
MAV_AUTOPILOT = 3       # ArduPilot type
```

## Performance Tuning

### 1. Bandwidth Optimization

```cpp
/**
 * @brief Optimize bandwidth usage for different link types
 * 
 * Adaptive configuration based on available bandwidth
 */

class BandwidthOptimizer {
private:
    struct BandwidthProfile {
        uint32_t max_baud_rate;
        uint8_t stream_rates[NUM_STREAMS];
        bool high_latency_mode;
    };
    
    // Predefined bandwidth profiles
    BandwidthProfile profiles[4] = {
        // Ultra low bandwidth (2400 baud satellite)
        {2400, {0,0,0,1,1,0,0,0}, true},
        
        // Low bandwidth (9600 baud radio)  
        {9600, {1,1,1,2,2,1,1,0}, false},
        
        // Medium bandwidth (57600 baud)
        {57600, {2,2,2,3,4,3,2,1}, false},
        
        // High bandwidth (115200+ baud)
        {115200, {4,4,4,5,10,5,4,2}, false}
    };
    
public:
    /**
     * @brief Select optimal profile for link bandwidth
     * @param baud_rate Available baud rate
     * @return Optimal bandwidth profile
     */
    const BandwidthProfile& select_profile(uint32_t baud_rate) {
        for (int i = 3; i >= 0; i--) {
            if (baud_rate >= profiles[i].max_baud_rate) {
                return profiles[i];
            }
        }
        return profiles[0]; // Fallback to lowest bandwidth
    }
    
    /**
     * @brief Apply bandwidth profile to GCS channel
     * @param chan GCS MAVLink channel
     * @param profile Bandwidth profile to apply
     */
    void apply_profile(GCS_MAVLINK* chan, const BandwidthProfile& profile) {
        // Set stream rates
        for (uint8_t i = 0; i < NUM_STREAMS; i++) {
            chan->set_stream_rate(i, profile.stream_rates[i]);
        }
        
        // Configure high latency mode if needed
        if (profile.high_latency_mode) {
            chan->set_high_latency_mode(true);
        }
    }
};
```

### 2. Message Prioritization

```cpp
/**
 * @brief Advanced message prioritization system
 * 
 * Ensures critical messages are transmitted first
 */

enum MessagePriority {
    PRIORITY_CRITICAL = 0,  // Safety-critical messages
    PRIORITY_HIGH = 1,      // Navigation data
    PRIORITY_NORMAL = 2,    // Sensor data
    PRIORITY_LOW = 3,       // Diagnostics
    PRIORITY_DEBUG = 4      // Debug information
};

class MessagePriorityManager {
private:
    struct PriorityQueue {
        ap_message msg_id;
        MessagePriority priority;
        uint32_t timestamp;
    };
    
    PriorityQueue _queue[MAX_DEFERRED_MESSAGES];
    uint8_t _queue_size;
    
public:
    /**
     * @brief Add message to priority queue
     * @param msg_id Message identifier
     * @param priority Message priority level
     */
    void enqueue_message(ap_message msg_id, MessagePriority priority) {
        if (_queue_size >= MAX_DEFERRED_MESSAGES) {
            // Queue full, drop lowest priority message
            drop_lowest_priority();
        }
        
        // Insert message in priority order
        uint8_t insert_pos = find_insert_position(priority);
        
        // Shift existing messages
        for (uint8_t i = _queue_size; i > insert_pos; i--) {
            _queue[i] = _queue[i-1];
        }
        
        // Insert new message
        _queue[insert_pos].msg_id = msg_id;
        _queue[insert_pos].priority = priority;
        _queue[insert_pos].timestamp = AP_HAL::millis();
        _queue_size++;
    }
    
    /**
     * @brief Get next message to transmit
     * @return Next message ID or MSG_LAST if queue empty
     */
    ap_message dequeue_message() {
        if (_queue_size == 0) {
            return MSG_LAST;
        }
        
        ap_message msg_id = _queue[0].msg_id;
        
        // Shift remaining messages
        for (uint8_t i = 0; i < _queue_size - 1; i++) {
            _queue[i] = _queue[i + 1];
        }
        _queue_size--;
        
        return msg_id;
    }
    
private:
    uint8_t find_insert_position(MessagePriority priority) {
        for (uint8_t i = 0; i < _queue_size; i++) {
            if (_queue[i].priority > priority) {
                return i;
            }
        }
        return _queue_size;
    }
    
    void drop_lowest_priority() {
        if (_queue_size == 0) return;
        
        uint8_t lowest_idx = 0;
        MessagePriority lowest_priority = _queue[0].priority;
        
        // Find lowest priority message
        for (uint8_t i = 1; i < _queue_size; i++) {
            if (_queue[i].priority > lowest_priority) {
                lowest_priority = _queue[i].priority;
                lowest_idx = i;
            }
        }
        
        // Remove lowest priority message
        for (uint8_t i = lowest_idx; i < _queue_size - 1; i++) {
            _queue[i] = _queue[i + 1];
        }
        _queue_size--;
    }
};
```

### 3. Buffer Management

```cpp
/**
 * @brief Intelligent buffer management for optimal throughput
 * 
 * Prevents buffer overflow and optimizes transmission timing
 */

class BufferManager {
private:
    static const uint16_t BUFFER_HIGH_WATER = 80;  // 80% full
    static const uint16_t BUFFER_LOW_WATER = 40;   // 40% full
    
    bool _flow_control_active;
    uint32_t _last_buffer_check;
    
public:
    BufferManager() : _flow_control_active(false), _last_buffer_check(0) {}
    
    /**
     * @brief Check if safe to transmit message
     * @param chan MAVLink channel
     * @param msg_len Message length in bytes
     * @return true if safe to transmit
     */
    bool can_transmit(GCS_MAVLINK* chan, uint16_t msg_len) {
        uint16_t space = chan->txspace();
        uint16_t buffer_size = chan->get_uart()->get_buffer_size();
        
        if (buffer_size == 0) {
            return true; // No buffer size info, assume OK
        }
        
        uint16_t used_percent = ((buffer_size - space) * 100) / buffer_size;
        
        // Implement hysteresis for flow control
        if (!_flow_control_active && used_percent > BUFFER_HIGH_WATER) {
            _flow_control_active = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Buffer flow control active");
        } else if (_flow_control_active && used_percent < BUFFER_LOW_WATER) {
            _flow_control_active = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Buffer flow control inactive");
        }
        
        // Only allow small critical messages when flow control active
        if (_flow_control_active) {
            return (msg_len < 32 && is_critical_message_type(msg_len));
        }
        
        // Normal operation: ensure message fits
        return space >= (msg_len + MAVLINK_NUM_NON_PAYLOAD_BYTES);
    }
    
    /**
     * @brief Optimize transmission timing
     * @param chan MAVLink channel
     */
    void optimize_transmission(GCS_MAVLINK* chan) {
        uint32_t now = AP_HAL::millis();
        
        // Check buffer status every 100ms
        if (now - _last_buffer_check > 100) {
            _last_buffer_check = now;
            
            uint16_t space = chan->txspace();
            uint16_t buffer_size = chan->get_uart()->get_buffer_size();
            
            if (buffer_size > 0) {
                uint16_t used_percent = ((buffer_size - space) * 100) / buffer_size;
                
                // Adjust transmission rate based on buffer usage
                if (used_percent > 90) {
                    // Buffer nearly full: emergency throttling
                    chan->set_rate_multiplier(0.25f);
                } else if (used_percent > 70) {
                    // Buffer getting full: reduce rate
                    chan->set_rate_multiplier(0.5f);
                } else if (used_percent < 30) {
                    // Buffer has space: increase rate if needed
                    chan->set_rate_multiplier(1.0f);
                }
            }
        }
    }
    
private:
    bool is_critical_message_type(uint16_t msg_len) {
        // Heartbeat, system status, and safety messages are always critical
        // These are typically small messages < 32 bytes
        return msg_len <= 32;
    }
};
```

## Troubleshooting

### 1. Common Connection Issues

```cpp
/**
 * @brief Diagnostic tools for connection troubleshooting
 * 
 * Helps identify and resolve common MAVLink communication issues
 */

class MAVLinkDiagnostics {
private:
    struct DiagnosticStats {
        uint32_t messages_sent;
        uint32_t messages_received;
        uint32_t parse_errors;
        uint32_t checksum_errors;
        uint32_t sequence_mismatches;
        uint32_t last_heartbeat;
        bool signing_enabled;
        bool signing_valid;
    };
    
    DiagnosticStats _stats[MAVLINK_COMM_NUM_BUFFERS];
    
public:
    /**
     * @brief Run comprehensive connection diagnostics
     * @param chan Channel number to diagnose
     */
    void run_diagnostics(uint8_t chan) {
        GCS_MAVLINK* link = gcs().chan(chan);
        if (!link) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Invalid channel %d", chan);
            return;
        }
        
        // Check basic connectivity
        if (!link->is_active()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Chan %d: Not active", chan);
            return;
        }
        
        // Check UART configuration
        AP_HAL::UARTDriver* uart = link->get_uart();
        if (!uart) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Chan %d: No UART", chan);
            return;
        }
        
        // Report UART settings
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Chan %d: Baud=%u, TX=%u, RX=%u", 
                     chan, uart->get_baud_rate(), 
                     uart->tx_pending(), uart->available());
        
        // Check message flow
        uint32_t now = AP_HAL::millis();
        if (now - _stats[chan].last_heartbeat > 5000) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                         "Chan %d: No heartbeat for %u ms", 
                         chan, now - _stats[chan].last_heartbeat);
        }
        
        // Report error statistics
        if (_stats[chan].parse_errors > 0) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                         "Chan %d: %u parse errors", 
                         chan, _stats[chan].parse_errors);
        }
        
        if (_stats[chan].checksum_errors > 0) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                         "Chan %d: %u checksum errors", 
                         chan, _stats[chan].checksum_errors);
        }
        
        // Check signing status
        if (_stats[chan].signing_enabled) {
            if (!_stats[chan].signing_valid) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, 
                             "Chan %d: Signing enabled but invalid", chan);
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                             "Chan %d: Signing active and valid", chan);
            }
        }
    }
    
    /**
     * @brief Update statistics for channel
     */
    void update_stats(uint8_t chan, const mavlink_message_t& msg) {
        if (chan >= MAVLINK_COMM_NUM_BUFFERS) return;
        
        _stats[chan].messages_received++;
        
        if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            _stats[chan].last_heartbeat = AP_HAL::millis();
        }
        
        // Update signing status
        mavlink_status_t* status = mavlink_get_channel_status(chan);
        if (status) {
            _stats[chan].signing_enabled = (status->signing != nullptr);
            if (status->signing) {
                _stats[chan].signing_valid = 
                    (status->signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING);
            }
        }
    }
    
    /**
     * @brief Generate comprehensive diagnostic report
     */
    void generate_report() {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "=== MAVLink Diagnostic Report ===");
        
        for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
            GCS_MAVLINK* chan = gcs().chan(i);
            if (chan && chan->is_active()) {
                run_diagnostics(i);
            }
        }
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "=== End Diagnostic Report ===");
    }
};
```

### 2. Parameter Synchronization Issues

```cpp
/**
 * @brief Troubleshoot parameter synchronization problems
 * 
 * Common issues: timeouts, corruption, version mismatches
 */

class ParameterTroubleshooting {
public:
    /**
     * @brief Diagnose parameter synchronization issues
     */
    static void diagnose_param_sync() {
        // Check parameter system health
        if (!AP_Param::check_var_info()) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, 
                         "Parameter system: var_info corrupted");
            return;
        }
        
        // Count total parameters
        uint16_t total_params = 0;
        AP_Param::ParamToken token;
        AP_Param* ap;
        
        for (ap = AP_Param::first(&token, nullptr); ap; 
             ap = AP_Param::next_scalar(&token, nullptr)) {
            total_params++;
        }
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                     "Parameter system: %u parameters loaded", total_params);
        
        // Check for parameter corruption
        uint16_t corrupted_count = 0;
        for (ap = AP_Param::first(&token, nullptr); ap; 
             ap = AP_Param::next_scalar(&token, nullptr)) {
            
            // Try to read parameter value
            float value = 0;
            if (!ap->copy_value(&value, token.type)) {
                corrupted_count++;
            }
        }
        
        if (corrupted_count > 0) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                         "Parameter system: %u corrupted parameters", 
                         corrupted_count);
        }
        
        // Check EEPROM/storage health
        if (!hal.storage->healthy()) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, 
                         "Parameter storage: EEPROM unhealthy");
        }
    }
    
    /**
     * @brief Recover from parameter corruption
     */
    static void recover_parameters() {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Attempting parameter recovery...");
        
        // Reset to factory defaults
        AP_Param::erase_all();
        
        // Force reload from var_info
        AP_Param::load_all();
        
        // Save clean parameter set
        AP_Param::save_all();
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                     "Parameter recovery complete");
    }
};
```

### 3. Message Signing Issues

```cpp
/**
 * @brief Troubleshoot MAVLink message signing problems
 * 
 * Helps resolve authentication and security issues
 */

class SigningTroubleshooting {
public:
    /**
     * @brief Diagnose message signing issues
     * @param chan Channel to diagnose
     */
    static void diagnose_signing(uint8_t chan) {
        GCS_MAVLINK* link = gcs().chan(chan);
        if (!link) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Invalid channel");
            return;
        }
        
        // Check if signing is enabled
        if (!link->signing_enabled()) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                         "Chan %d: Signing not enabled", chan);
            return;
        }
        
        mavlink_status_t* status = mavlink_get_channel_status(chan);
        if (!status || !status->signing) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, 
                         "Chan %d: Signing status unavailable", chan);
            return;
        }
        
        // Check signing configuration
        mavlink_signing_t* signing = status->signing;
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                     "Chan %d: Signing flags=0x%02X", 
                     chan, signing->flags);
        
        // Check timestamp validity
        uint64_t timestamp = signing->timestamp;
        if (timestamp == 0) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                         "Chan %d: Invalid signing timestamp", chan);
        }
        
        // Check for timestamp rollback
        static uint64_t last_timestamp[MAVLINK_COMM_NUM_BUFFERS] = {0};
        if (timestamp < last_timestamp[chan]) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, 
                         "Chan %d: Timestamp rollback detected", chan);
        }
        last_timestamp[chan] = timestamp;
        
        // Verify secret key is set
        bool key_set = false;
        for (uint8_t i = 0; i < MAVLINK_SIGNING_SECRET_KEY_LEN; i++) {
            if (signing->secret_key[i] != 0) {
                key_set = true;
                break;
            }
        }
        
        if (!key_set) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, 
                         "Chan %d: Signing key not set", chan);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                         "Chan %d: Signing key configured", chan);
        }
    }
    
    /**
     * @brief Reset signing configuration
     * @param chan Channel to reset
     */
    static void reset_signing(uint8_t chan) {
        GCS_MAVLINK* link = gcs().chan(chan);
        if (!link) {
            return;
        }
        
        // Disable signing temporarily
        link->disable_signing();
        
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Chan %d: Signing reset", chan);
        
        // Signing will be re-enabled on next SETUP_SIGNING message
    }
};
```

## Code Examples

### 1. Basic Integration Example

This example from the routing demonstration shows fundamental MAVLink integration:

```cpp
/**
 * @brief Basic MAVLink integration example
 * 
 * Derived from libraries/GCS_MAVLink/examples/routing/routing.cpp
 * Demonstrates message creation, routing, and processing
 */

#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <AP_Common/AP_FWVersion.h>
#include <AP_SerialManager/AP_SerialManager.h>

// HAL instance
const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// Required components
AP_SerialManager _serialmanager;
GCS_Dummy _gcs;

// MAVLink routing and status
static MAVLink_routing routing;
static mavlink_status_t status;

/**
 * @brief System initialization
 * 
 * Sets up GCS communication and MAVLink routing
 */
void setup(void) {
    hal.console->printf("MAVLink integration example startup...\n");
    
    // Initialize GCS subsystem
    gcs().init();
    gcs().setup_console();
    
    hal.console->printf("GCS initialization complete\n");
}

/**
 * @brief Main execution loop
 * 
 * Demonstrates various MAVLink message handling scenarios
 */
void loop(void) {
    uint16_t err_count = 0;
    
    // Test scenario 1: Heartbeat message (should be processed locally)
    mavlink_message_t msg;
    mavlink_heartbeat_t heartbeat = {0};
    heartbeat.type = MAV_TYPE_QUADROTOR;
    heartbeat.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
    heartbeat.system_status = MAV_STATE_ACTIVE;
    
    mavlink_msg_heartbeat_encode_status(3, 1, &status, &msg, &heartbeat);
    
    GCS_MAVLINK *dummy_link = gcs().chan(0);
    
    if (!routing.check_and_forward(*dummy_link, msg)) {
        hal.console->printf("ERROR: Heartbeat should be processed locally\n");
        err_count++;
    }
    
    // Test scenario 2: Non-targeted message (should be processed locally)
    mavlink_attitude_t attitude = {0};
    attitude.roll = 0.1f;    // 0.1 radian roll
    attitude.pitch = 0.05f;  // 0.05 radian pitch  
    attitude.yaw = 1.57f;    // 90 degrees yaw
    attitude.rollspeed = 0.01f;
    attitude.pitchspeed = 0.01f;
    attitude.yawspeed = 0.02f;
    
    mavlink_msg_attitude_encode_status(3, 1, &status, &msg, &attitude);
    
    if (!routing.check_and_forward(*dummy_link, msg)) {
        hal.console->printf("ERROR: Attitude should be processed locally\n");
        err_count++;
    }
    
    // Test scenario 3: Targeted message for different system
    mavlink_param_set_t param_set = {0};
    param_set.target_system = mavlink_system.sysid + 1;  // Different system
    param_set.target_component = mavlink_system.compid;
    param_set.param_value = 1.0f;
    strcpy(param_set.param_id, "TEST_PARAM");
    param_set.param_type = MAV_PARAM_TYPE_REAL32;
    
    mavlink_msg_param_set_encode_status(3, 1, &status, &msg, &param_set);
    
    if (routing.check_and_forward(*dummy_link, msg)) {
        hal.console->printf("ERROR: Param set for other system should not be processed locally\n");
        err_count++;
    }
    
    // Test scenario 4: Targeted message for our system
    param_set.target_system = mavlink_system.sysid;    // Our system
    param_set.target_component = mavlink_system.compid; // Our component
    
    mavlink_msg_param_set_encode_status(3, 1, &status, &msg, &param_set);
    
    if (!routing.check_and_forward(*dummy_link, msg)) {
        hal.console->printf("ERROR: Param set for our system should be processed locally\n");
        err_count++;
    }
    
    // Test scenario 5: Broadcast message
    param_set.target_system = 0;  // Broadcast
    param_set.target_component = mavlink_system.compid + 1;
    
    mavlink_msg_param_set_encode_status(3, 1, &status, &msg, &param_set);
    
    if (!routing.check_and_forward(*dummy_link, msg)) {
        hal.console->printf("ERROR: Broadcast message should be processed locally\n");
        err_count++;
    }
    
    // Report results
    if (err_count == 0) {
        hal.console->printf("All routing tests passed!\n");
    } else {
        hal.console->printf("ERROR: %u routing tests failed\n", err_count);
    }
    
    // Wait before next test cycle
    hal.scheduler->delay(1000);
}

// Main entry point
AP_HAL_MAIN();
```

### 2. Custom Message Handler

```cpp
/**
 * @brief Custom message handler implementation
 * 
 * Shows how to extend GCS_MAVLink with custom message processing
 */

class CustomMessageHandler : public GCS_MAVLINK {
public:
    using GCS_MAVLINK::GCS_MAVLINK; // Inherit constructors
    
protected:
    /**
     * @brief Handle custom application-specific messages
     * @param msg Incoming MAVLink message
     * @return true if message was handled
     */
    bool handle_guided_target(const mavlink_message_t &msg) override {
        switch (msg.msgid) {
        case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
            return handle_set_position_target_local_ned(msg);
            
        case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
            return handle_set_attitude_target(msg);
            
        case MAVLINK_MSG_ID_SET_ACTUATOR_CONTROL_TARGET:
            return handle_set_actuator_control_target(msg);
            
        default:
            return GCS_MAVLINK::handle_guided_target(msg);
        }
    }
    
private:
    /**
     * @brief Handle position target commands
     * @param msg MAVLink message containing position target
     * @return true if command was accepted
     */
    bool handle_set_position_target_local_ned(const mavlink_message_t& msg) {
        mavlink_set_position_target_local_ned_t packet;
        mavlink_msg_set_position_target_local_ned_decode(&msg, &packet);
        
        // Validate target system/component
        if (!check_target_system(packet.target_system, packet.target_component)) {
            return false;
        }
        
        // Safety checks
        if (!vehicle.motors->armed()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Position target rejected: not armed");
            return false;
        }
        
        if (!vehicle.in_guided_mode()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Position target rejected: not in guided mode");
            return false;
        }
        
        // Process position target based on type mask
        Vector3f pos_target;
        Vector3f vel_target;
        bool pos_valid = false;
        bool vel_valid = false;
        
        // Position targets
        if (!(packet.type_mask & POSITION_TARGET_TYPEMASK_X_IGNORE)) {
            pos_target.x = packet.x;
            pos_valid = true;
        }
        if (!(packet.type_mask & POSITION_TARGET_TYPEMASK_Y_IGNORE)) {
            pos_target.y = packet.y;
            pos_valid = true;
        }
        if (!(packet.type_mask & POSITION_TARGET_TYPEMASK_Z_IGNORE)) {
            pos_target.z = packet.z;
            pos_valid = true;
        }
        
        // Velocity targets
        if (!(packet.type_mask & POSITION_TARGET_TYPEMASK_VX_IGNORE)) {
            vel_target.x = packet.vx;
            vel_valid = true;
        }
        if (!(packet.type_mask & POSITION_TARGET_TYPEMASK_VY_IGNORE)) {
            vel_target.y = packet.vy;
            vel_valid = true;
        }
        if (!(packet.type_mask & POSITION_TARGET_TYPEMASK_VZ_IGNORE)) {
            vel_target.z = packet.vz;
            vel_valid = true;
        }
        
        // Apply targets to vehicle
        if (pos_valid && vel_valid) {
            // Combined position and velocity target
            vehicle.guided_mode.set_destination_and_velocity(pos_target, vel_target);
        } else if (pos_valid) {
            // Position only target
            vehicle.guided_mode.set_destination(pos_target);
        } else if (vel_valid) {
            // Velocity only target
            vehicle.guided_mode.set_velocity(vel_target);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Position target rejected: no valid targets");
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief Check if message is targeted at this system
     * @param target_system Target system ID
     * @param target_component Target component ID
     * @return true if message is for this system
     */
    bool check_target_system(uint8_t target_system, uint8_t target_component) {
        // Accept broadcast messages
        if (target_system == 0) {
            return true;
        }
        
        // Check system ID
        if (target_system != mavlink_system.sysid) {
            return false;
        }
        
        // Accept messages for any component of this system
        if (target_component == 0) {
            return true;
        }
        
        // Check specific component ID
        return (target_component == mavlink_system.compid);
    }
};
```

### 3. Multi-Channel Management

```cpp
/**
 * @brief Advanced multi-channel management example
 * 
 * Demonstrates sophisticated channel management and load balancing
 */

class AdvancedChannelManager {
private:
    struct ChannelMetrics {
        uint32_t bytes_sent;
        uint32_t bytes_received;
        uint32_t message_count;
        uint32_t error_count;
        uint16_t average_latency;
        uint8_t link_quality;
        bool is_primary;
    };
    
    ChannelMetrics _metrics[MAVLINK_COMM_NUM_BUFFERS];
    uint8_t _primary_channel;
    uint32_t _last_metrics_update;
    
public:
    AdvancedChannelManager() : _primary_channel(0), _last_metrics_update(0) {
        memset(_metrics, 0, sizeof(_metrics));
        _metrics[0].is_primary = true; // Channel 0 starts as primary
    }
    
    /**
     * @brief Initialize multi-channel system
     */
    void init() {
        // Configure primary telemetry channel
        configure_channel(0, "Primary Telemetry", 57600);
        
        // Configure secondary channel for companion computer
        configure_channel(1, "Companion Computer", 921600);
        
        // Configure backup radio channel
        configure_channel(2, "Backup Radio", 57600);
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Multi-channel system initialized");
    }
    
    /**
     * @brief Configure individual channel
     * @param chan Channel number
     * @param name Channel name for logging
     * @param baud_rate Communication baud rate
     */
    void configure_channel(uint8_t chan, const char* name, uint32_t baud_rate) {
        if (chan >= MAVLINK_COMM_NUM_BUFFERS) {
            return;
        }
        
        GCS_MAVLINK* link = gcs().chan(chan);
        if (!link) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Failed to get channel %d", chan);
            return;
        }
        
        // Configure channel-specific stream rates
        if (chan == 0) {
            // Primary: Full telemetry
            configure_primary_streams(link);
        } else if (chan == 1) {
            // Companion: High-rate essential data
            configure_companion_streams(link);
        } else {
            // Backup: Minimal telemetry
            configure_backup_streams(link);
        }
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                     "Channel %d (%s) configured at %u baud", 
                     chan, name, baud_rate);
    }
    
    /**
     * @brief Update channel metrics and health
     */
    void update_metrics() {
        uint32_t now = AP_HAL::millis();
        
        // Update metrics every 5 seconds
        if (now - _last_metrics_update < 5000) {
            return;
        }
        _last_metrics_update = now;
        
        for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
            GCS_MAVLINK* chan = gcs().chan(i);
            if (!chan || !chan->is_active()) {
                continue;
            }
            
            // Update link quality based on radio status
            mavlink_status_t* status = mavlink_get_channel_status(i);
            if (status) {
                // Simple link quality calculation
                _metrics[i].link_quality = calculate_link_quality(status);
            }
            
            // Check if primary channel needs to be switched
            if (_metrics[i].is_primary && _metrics[i].link_quality < 30) {
                switch_primary_channel();
            }
        }
        
        // Log metrics for debugging
        log_channel_metrics();
    }
    
    /**
     * @brief Switch to best available channel as primary
     */
    void switch_primary_channel() {
        uint8_t best_channel = 0;
        uint8_t best_quality = 0;
        
        // Find channel with best link quality
        for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
            GCS_MAVLINK* chan = gcs().chan(i);
            if (chan && chan->is_active() && 
                _metrics[i].link_quality > best_quality) {
                best_quality = _metrics[i].link_quality;
                best_channel = i;
            }
        }
        
        // Switch primary channel if better option found
        if (best_channel != _primary_channel) {
            _metrics[_primary_channel].is_primary = false;
            _metrics[best_channel].is_primary = true;
            _primary_channel = best_channel;
            
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                         "Primary channel switched to %d (quality: %d%%)", 
                         best_channel, best_quality);
        }
    }
    
private:
    void configure_primary_streams(GCS_MAVLINK* chan) {
        // Full telemetry for ground control station
        static const uint8_t rates[] = {2, 2, 2, 3, 4, 3, 2, 1}; // All streams
        for (uint8_t i = 0; i < ARRAY_SIZE(rates); i++) {
            chan->set_stream_rate(i, rates[i]);
        }
    }
    
    void configure_companion_streams(GCS_MAVLINK* chan) {
        // High-rate essential data for companion computer
        static const uint8_t rates[] = {4, 1, 1, 10, 20, 1, 1, 0}; // Selective streams
        for (uint8_t i = 0; i < ARRAY_SIZE(rates); i++) {
            chan->set_stream_rate(i, rates[i]);
        }
    }
    
    void configure_backup_streams(GCS_MAVLINK* chan) {
        // Minimal telemetry for backup radio
        static const uint8_t rates[] = {1, 1, 0, 2, 2, 1, 0, 0}; // Essential only
        for (uint8_t i = 0; i < ARRAY_SIZE(rates); i++) {
            chan->set_stream_rate(i, rates[i]);
        }
    }
    
    uint8_t calculate_link_quality(mavlink_status_t* status) {
        // Placeholder link quality calculation
        // In real implementation, use radio-specific metrics
        return 75; // Assume good quality for example
    }
    
    void log_channel_metrics() {
        for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
            if (gcs().chan(i) && gcs().chan(i)->is_active()) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                             "Chan %d: Quality=%d%% %s", 
                             i, _metrics[i].link_quality,
                             _metrics[i].is_primary ? "[PRIMARY]" : "");
            }
        }
    }
};
```

## Security Considerations

### 1. Message Signing Configuration

```cpp
/**
 * @brief Enable and configure MAVLink message signing
 * 
 * Provides authentication and anti-replay protection
 */

// Enable signing on primary channel
SERIAL1_OPTIONS = 1     # Enable signing
SIGNING_KEY = "your_32_byte_secret_key_here"  # Set secret key

/**
 * @brief Setup signing for secure communications
 */
void setup_message_signing() {
    // Configure signing parameters
    uint8_t secret_key[MAVLINK_SIGNING_SECRET_KEY_LEN] = {
        // 32-byte secret key (example - use your own!)
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
        0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x10,
        0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18,
        0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f, 0x20
    };
    
    // Enable signing on channel 0
    GCS_MAVLINK* chan = gcs().chan(0);
    if (chan) {
        chan->setup_signing(secret_key, AP_HAL::millis() * 1000);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Message signing enabled");
    }
}
```

### 2. Access Control

```cpp
/**
 * @brief Implement access control for critical commands
 */

class AccessController {
private:
    struct AuthorizedSystem {
        uint8_t system_id;
        uint8_t component_id;
        uint32_t permissions;
        uint32_t last_seen;
    };
    
    static const uint32_t PERM_PARAMETER_WRITE = (1 << 0);
    static const uint32_t PERM_MISSION_WRITE   = (1 << 1);
    static const uint32_t PERM_COMMAND_LONG    = (1 << 2);
    static const uint32_t PERM_ARMED_COMMANDS  = (1 << 3);
    
    AuthorizedSystem _authorized_systems[8];
    uint8_t _num_authorized;
    
public:
    /**
     * @brief Check if system is authorized for operation
     * @param system_id Source system ID
     * @param component_id Source component ID
     * @param required_permission Required permission flags
     * @return true if authorized
     */
    bool is_authorized(uint8_t system_id, uint8_t component_id, 
                      uint32_t required_permission) {
        
        // Always allow commands from autopilot itself
        if (system_id == mavlink_system.sysid) {
            return true;
        }
        
        // Check authorized systems list
        for (uint8_t i = 0; i < _num_authorized; i++) {
            if (_authorized_systems[i].system_id == system_id &&
                (_authorized_systems[i].component_id == component_id ||
                 _authorized_systems[i].component_id == 0)) {
                
                // Check permissions
                if ((_authorized_systems[i].permissions & required_permission) == 
                    required_permission) {
                    
                    // Update last seen timestamp
                    _authorized_systems[i].last_seen = AP_HAL::millis();
                    return true;
                }
            }
        }
        
        return false;
    }
    
    /**
     * @brief Add authorized system
     */
    void add_authorized_system(uint8_t system_id, uint8_t component_id, 
                              uint32_t permissions) {
        if (_num_authorized >= ARRAY_SIZE(_authorized_systems)) {
            return;
        }
        
        _authorized_systems[_num_authorized].system_id = system_id;
        _authorized_systems[_num_authorized].component_id = component_id;
        _authorized_systems[_num_authorized].permissions = permissions;
        _authorized_systems[_num_authorized].last_seen = AP_HAL::millis();
        _num_authorized++;
    }
};
```

## Conclusion

This integration guide provides comprehensive coverage of GCS_MAVLink library integration patterns, from basic ground control station setup to advanced multi-channel configurations. The examples demonstrate real-world implementation patterns derived from the ArduPilot codebase, ensuring reliable and efficient communication between the autopilot and external systems.

**Key Takeaways:**

1. **Start Simple**: Begin with basic single-channel configuration before advancing to multi-channel setups
2. **Monitor Performance**: Implement diagnostics and monitoring to ensure optimal communication
3. **Plan for Failure**: Design redundant communication paths and robust error handling
4. **Security First**: Enable message signing and access control for production deployments
5. **Test Thoroughly**: Use the provided diagnostic tools to validate your integration

For additional support and advanced configuration examples, refer to the [Architecture Guide](architecture.md) and [Protocol Documentation](protocols.md) in this documentation suite.

**References:**
- Source: `libraries/GCS_MAVLink/examples/routing/routing.cpp` - Basic routing demonstration
- Source: `libraries/GCS_MAVLink/GCS_Common.cpp` - Core communication implementation  
- Source: `libraries/GCS_MAVLink/MAVLink_routing.cpp` - Message routing algorithms
- Source: `libraries/GCS_MAVLink/GCS_Signing.cpp` - Message signing implementation
- ArduPilot MAVLink Documentation: https://ardupilot.org/dev/docs/mavlink-basics.html
- MAVLink Protocol Specification: https://mavlink.io/en/