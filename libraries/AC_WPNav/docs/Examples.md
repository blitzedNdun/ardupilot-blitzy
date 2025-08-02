# AC_WPNav Library Examples and Integration Guide

## Table of Contents

1. [Introduction](#introduction)
2. [Library Overview](#library-overview)
3. [Basic Setup](#basic-setup)
4. [Waypoint Navigation Examples](#waypoint-navigation-examples)
5. [Circle Navigation Examples](#circle-navigation-examples)
6. [Loiter Examples](#loiter-examples)
7. [Advanced Usage](#advanced-usage)
8. [Integration Examples](#integration-examples)
9. [Parameter Configuration](#parameter-configuration)
10. [Troubleshooting Guide](#troubleshooting-guide)
11. [Performance Optimization](#performance-optimization)
12. [Mission Planning Examples](#mission-planning-examples)

## Introduction

The AC_WPNav library provides sophisticated waypoint navigation capabilities for ArduPilot autonomous vehicles. This comprehensive guide demonstrates practical usage patterns, integration techniques, and best practices for implementing navigation features in autonomous vehicle control systems.

### Key Capabilities

- **3D Waypoint Navigation**: Smooth trajectory generation between waypoints with S-curve profiles
- **Spline Interpolation**: Curved flight paths for natural and efficient navigation
- **Terrain Following**: Altitude-above-terrain navigation using rangefinder or terrain database
- **Circle Navigation**: Orbital flight patterns for surveillance and inspection missions
- **Loiter Control**: Station-keeping with pilot input processing and obstacle avoidance
- **Real-time Performance**: Deterministic execution at rates up to 400Hz for safety-critical operations

## Library Overview

### Core Components

The AC_WPNav library consists of three main navigation controllers:

```cpp
// Primary waypoint navigation with spline support
AC_WPNav waypoint_nav(ahrs_view, pos_control, attitude_control);

// Circular orbital navigation for surveillance patterns
AC_Circle circle_nav(ahrs_view, pos_control);

// Position hold and pilot-assisted loiter
AC_Loiter loiter_control(pos_control, attitude_control);
```

### Architecture Integration

```mermaid
graph TD
    A[Vehicle Control Code] --> B[AC_WPNav Controller]
    A --> C[AC_Circle Controller]
    A --> D[AC_Loiter Controller]
    
    B --> E[AC_PosControl]
    C --> E
    D --> E
    
    E --> F[AC_AttitudeControl]
    F --> G[Motor/Servo Outputs]
    
    H[AP_AHRS] --> B
    H --> C
    H --> D
    H --> E
    
    I[Parameter System] --> B
    I --> C
    I --> D
```

## Basic Setup

### 1. Controller Initialization

```cpp
/**
 * @brief Initialize waypoint navigation controller with required subsystems
 * 
 * This example demonstrates proper initialization of the AC_WPNav controller
 * with all required subsystem references for autonomous navigation operations.
 */

// In vehicle class header (e.g., Copter.h)
class Copter {
private:
    AP_AHRS_NavEKF ahrs;
    AC_AttitudeControl_t *attitude_control;
    AC_PosControl *pos_control;
    AC_WPNav *wp_nav;
    AC_Circle *circle_nav;
    AC_Loiter *loiter;

public:
    void init_navigation_controllers();
    void setup_navigation_parameters();
};

// Implementation in vehicle setup code
void Copter::init_navigation_controllers()
{
    // Initialize position control first - required for waypoint navigation
    pos_control = new AC_PosControl(ahrs, 
                                   *motors, 
                                   *attitude_control);

    // Initialize waypoint navigation with subsystem references
    wp_nav = new AC_WPNav(ahrs_view, 
                         *pos_control, 
                         *attitude_control);

    // Initialize circular navigation for orbital patterns
    circle_nav = new AC_Circle(ahrs_view, *pos_control);

    // Initialize loiter controller for station-keeping
    loiter = new AC_Loiter(*pos_control, *attitude_control);

    // Verify all controllers initialized successfully
    if (!wp_nav || !circle_nav || !loiter) {
        AP::internalerror().error(AP_InternalError::error_t::flow_of_control);
    }
}
```

### 2. Parameter Configuration

```cpp
/**
 * @brief Configure navigation parameters for optimal performance
 * 
 * This example shows how to configure key navigation parameters for different
 * vehicle types and mission requirements.
 */

void Copter::setup_navigation_parameters()
{
    // Configure waypoint navigation speeds for multirotor operations
    // Values in cm/s - adjust based on vehicle size and mission requirements
    g.param_wpnav_speed.set_and_save(1000);        // 10 m/s horizontal speed
    g.param_wpnav_speed_up.set_and_save(250);      // 2.5 m/s climb rate
    g.param_wpnav_speed_down.set_and_save(150);    // 1.5 m/s descent rate

    // Configure acceleration limits for smooth navigation
    // Values in cm/s² - balance responsiveness with smoothness
    g.param_wpnav_accel.set_and_save(250);         // 2.5 m/s² horizontal accel
    g.param_wpnav_accel_z.set_and_save(100);       // 1.0 m/s² vertical accel
    g.param_wpnav_accel_c.set_and_save(500);       // 5.0 m/s² cornering accel

    // Configure waypoint arrival criteria
    g.param_wpnav_radius.set_and_save(200);        // 2m waypoint radius

    // Configure jerk limiting for passenger comfort
    g.param_wpnav_jerk.set_and_save(5.0f);         // 5 m/s³ jerk limit

    // Enable terrain following if rangefinder available
    g.param_wpnav_rfnd_use.set_and_save(1);        // Enable rangefinder use

    // Set terrain margin for safety
    g.param_wpnav_ter_margin.set_and_save(10.0f);  // 10m terrain margin
}
```

### 3. Controller Initialization

```cpp
/**
 * @brief Initialize navigation system before flight operations
 * 
 * This example demonstrates the required initialization sequence before
 * beginning any navigation operations.
 */

bool Copter::init_navigation_system()
{
    // Initialize waypoint navigation with default parameters
    // Must be called before any navigation operations
    wp_nav->wp_and_spline_init_cm();

    // Verify initialization completed successfully
    if (!wp_nav->is_active()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "WPNav init failed");
        return false;
    }

    // Initialize circle navigation
    circle_nav->init();

    // Initialize loiter controller
    loiter->init_target();

    gcs().send_text(MAV_SEVERITY_INFO, "Navigation system initialized");
    return true;
}
```

## Waypoint Navigation Examples

### 1. Basic Waypoint Navigation

```cpp
/**
 * @brief Basic waypoint navigation implementation
 * 
 * This example demonstrates setting a waypoint destination and executing
 * navigation with proper error handling and status monitoring.
 */

class WaypointNavigation {
private:
    AC_WPNav &wp_nav;
    bool navigation_active;
    uint32_t nav_start_time;

public:
    WaypointNavigation(AC_WPNav &nav) : wp_nav(nav), navigation_active(false) {}

    // Set destination using geographic coordinates
    bool set_destination_location(const Location &target_loc)
    {
        // Validate target location
        if (!target_loc.is_valid()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Invalid destination location");
            return false;
        }

        // Set waypoint destination - handles coordinate conversion internally
        if (!wp_nav.set_wp_destination_loc(target_loc)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set waypoint destination");
            return false;
        }

        navigation_active = true;
        nav_start_time = AP_HAL::millis();
        
        gcs().send_text(MAV_SEVERITY_INFO, "Waypoint navigation started");
        return true;
    }

    // Set destination using NEU coordinates (advanced)
    bool set_destination_neu(const Vector3f &target_neu_cm, bool terrain_alt = false)
    {
        // Validate NEU coordinates - check reasonable bounds
        if (target_neu_cm.length() > 10000000) {  // 100km limit
            gcs().send_text(MAV_SEVERITY_ERROR, "Destination too far from origin");
            return false;
        }

        // Set destination with optional terrain-relative altitude
        if (!wp_nav.set_wp_destination_NEU_cm(target_neu_cm, terrain_alt)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set NEU destination");
            return false;
        }

        navigation_active = true;
        nav_start_time = AP_HAL::millis();
        return true;
    }

    // Main navigation update - call at 50-400Hz
    void update_navigation()
    {
        if (!navigation_active) {
            return;
        }

        // Execute waypoint navigation update
        if (!wp_nav.update_wpnav()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Navigation update failed");
            // Continue trying - temporary failures are common
        }

        // Check for waypoint arrival
        if (wp_nav.reached_wp_destination()) {
            gcs().send_text(MAV_SEVERITY_INFO, "Waypoint reached");
            navigation_active = false;
            
            // Calculate navigation time for performance monitoring
            uint32_t nav_time = AP_HAL::millis() - nav_start_time;
            gcs().send_text(MAV_SEVERITY_INFO, "Navigation time: %u ms", nav_time);
        }

        // Monitor navigation performance
        monitor_navigation_performance();
    }

private:
    void monitor_navigation_performance()
    {
        // Get distance to destination for monitoring
        float distance_cm = wp_nav.get_wp_distance_to_destination_cm();
        float distance_m = distance_cm * 0.01f;

        // Get crosstrack error for performance assessment
        float crosstrack_error_m = wp_nav.crosstrack_error();

        // Log navigation status every 5 seconds
        static uint32_t last_status_ms = 0;
        uint32_t now = AP_HAL::millis();
        if (now - last_status_ms > 5000) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Distance: %.1fm, Crosstrack: %.1fm", 
                           distance_m, crosstrack_error_m);
            last_status_ms = now;
        }

        // Check for excessive crosstrack error
        if (crosstrack_error_m > 10.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "High crosstrack error: %.1fm", crosstrack_error_m);
        }
    }
};
```

### 2. Multi-Waypoint Mission Execution

```cpp
/**
 * @brief Multi-waypoint mission execution with sequence management
 * 
 * This example demonstrates executing a sequence of waypoints with automatic
 * progression and proper next-waypoint optimization.
 */

class MissionExecutor {
private:
    AC_WPNav &wp_nav;
    std::vector<Location> waypoints;
    size_t current_waypoint_index;
    bool mission_active;

public:
    MissionExecutor(AC_WPNav &nav) : wp_nav(nav), current_waypoint_index(0), mission_active(false) {}

    // Load mission waypoints
    bool load_mission(const std::vector<Location> &mission_waypoints)
    {
        if (mission_waypoints.empty()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Empty mission");
            return false;
        }

        waypoints = mission_waypoints;
        current_waypoint_index = 0;
        mission_active = false;

        gcs().send_text(MAV_SEVERITY_INFO, "Mission loaded: %u waypoints", 
                       (unsigned)waypoints.size());
        return true;
    }

    // Start mission execution
    bool start_mission()
    {
        if (waypoints.empty()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "No mission loaded");
            return false;
        }

        return navigate_to_current_waypoint();
    }

    // Update mission execution - call at main loop rate
    void update()
    {
        if (!mission_active) {
            return;
        }

        // Update waypoint navigation
        wp_nav.update_wpnav();

        // Check for waypoint arrival
        if (wp_nav.reached_wp_destination()) {
            advance_to_next_waypoint();
        }
    }

private:
    bool navigate_to_current_waypoint()
    {
        if (current_waypoint_index >= waypoints.size()) {
            gcs().send_text(MAV_SEVERITY_INFO, "Mission complete");
            mission_active = false;
            return false;
        }

        Location current_wp = waypoints[current_waypoint_index];

        // Set destination with next waypoint optimization
        if (has_next_waypoint()) {
            Location next_wp = waypoints[current_waypoint_index + 1];
            
            // Set current destination
            if (!wp_nav.set_wp_destination_loc(current_wp)) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set waypoint %u", 
                               (unsigned)current_waypoint_index);
                return false;
            }

            // Provide next waypoint for trajectory optimization
            if (!wp_nav.set_wp_destination_next_loc(next_wp)) {
                gcs().send_text(MAV_SEVERITY_WARNING, "Next waypoint optimization failed");
                // Continue anyway - not critical
            }
        } else {
            // Last waypoint - no optimization needed
            if (!wp_nav.set_wp_destination_loc(current_wp)) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set final waypoint");
                return false;
            }
        }

        mission_active = true;
        gcs().send_text(MAV_SEVERITY_INFO, "Navigating to waypoint %u/%u", 
                       (unsigned)(current_waypoint_index + 1), 
                       (unsigned)waypoints.size());
        return true;
    }

    void advance_to_next_waypoint()
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Waypoint %u reached", 
                       (unsigned)(current_waypoint_index + 1));

        current_waypoint_index++;
        
        if (current_waypoint_index >= waypoints.size()) {
            gcs().send_text(MAV_SEVERITY_INFO, "Mission complete - all waypoints reached");
            mission_active = false;
        } else {
            navigate_to_current_waypoint();
        }
    }

    bool has_next_waypoint() const
    {
        return (current_waypoint_index + 1) < waypoints.size();
    }

public:
    // Mission status accessors
    bool is_mission_active() const { return mission_active; }
    size_t get_current_waypoint_index() const { return current_waypoint_index; }
    size_t get_total_waypoints() const { return waypoints.size(); }
    float get_mission_progress() const 
    {
        if (waypoints.empty()) return 0.0f;
        return (float)current_waypoint_index / waypoints.size() * 100.0f;
    }
};
```

### 3. Dynamic Speed Control

```cpp
/**
 * @brief Dynamic speed control during waypoint navigation
 * 
 * This example demonstrates how to adjust navigation speeds in real-time
 * based on conditions, distance to destination, or mission requirements.
 */

class DynamicSpeedController {
private:
    AC_WPNav &wp_nav;
    float base_speed_cms;
    float current_speed_cms;

public:
    DynamicSpeedController(AC_WPNav &nav) : wp_nav(nav)
    {
        base_speed_cms = wp_nav.get_default_speed_NE_cms();
        current_speed_cms = base_speed_cms;
    }

    // Adjust speed based on distance to destination
    void update_speed_for_approach()
    {
        float distance_cm = wp_nav.get_wp_distance_to_destination_cm();
        float distance_m = distance_cm * 0.01f;

        float target_speed_cms;

        if (distance_m > 50.0f) {
            // Far from waypoint - use full speed
            target_speed_cms = base_speed_cms;
        } else if (distance_m > 20.0f) {
            // Medium distance - scale speed linearly
            float scale = (distance_m - 20.0f) / 30.0f;  // Scale from 0 to 1
            target_speed_cms = base_speed_cms * (0.5f + 0.5f * scale);
        } else {
            // Close to waypoint - use minimum speed
            target_speed_cms = base_speed_cms * 0.5f;
        }

        // Apply speed change smoothly
        if (fabsf(target_speed_cms - current_speed_cms) > 10.0f) {
            current_speed_cms = target_speed_cms;
            wp_nav.set_speed_NE_cms(current_speed_cms);
            
            gcs().send_text(MAV_SEVERITY_INFO, "Speed adjusted to %.1f m/s", 
                           current_speed_cms * 0.01f);
        }
    }

    // Set speed based on mission segment type
    void set_speed_for_mission_segment(enum SegmentType type)
    {
        float target_speed_cms;

        switch (type) {
        case SEGMENT_SURVEY:
            target_speed_cms = base_speed_cms * 0.7f;  // Slower for survey accuracy
            break;
        case SEGMENT_TRANSIT:
            target_speed_cms = base_speed_cms;         // Full speed for transit
            break;
        case SEGMENT_APPROACH:
            target_speed_cms = base_speed_cms * 0.4f;  // Very slow for approach
            break;
        default:
            target_speed_cms = base_speed_cms;
            break;
        }

        current_speed_cms = target_speed_cms;
        wp_nav.set_speed_NE_cms(current_speed_cms);
    }

    // Adjust vertical speeds for terrain following
    void configure_vertical_speeds_for_terrain()
    {
        // More conservative vertical speeds for terrain following
        wp_nav.set_speed_up_cms(150);    // 1.5 m/s climb
        wp_nav.set_speed_down_cms(100);  // 1.0 m/s descent

        gcs().send_text(MAV_SEVERITY_INFO, "Vertical speeds configured for terrain following");
    }

private:
    enum SegmentType {
        SEGMENT_SURVEY,
        SEGMENT_TRANSIT,
        SEGMENT_APPROACH
    };
};
```

## Circle Navigation Examples

### 1. Basic Circle Navigation

```cpp
/**
 * @brief Basic circular orbital navigation implementation
 * 
 * This example demonstrates setting up circular flight patterns for
 * surveillance, inspection, and mapping operations.
 */

class CircleNavigation {
private:
    AC_Circle &circle_nav;
    Vector3f circle_center_neu_cm;
    bool circle_active;

public:
    CircleNavigation(AC_Circle &nav) : circle_nav(nav), circle_active(false) {}

    // Start circular navigation at current position
    bool start_circle_here(float radius_cm, float rate_deg_per_sec = 10.0f)
    {
        // Get current position as circle center
        Vector3f current_pos_neu_cm;
        if (!AP::ahrs().get_relative_position_NEU_origin(current_pos_neu_cm)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Position estimate unavailable");
            return false;
        }

        return start_circle_at_position(current_pos_neu_cm, radius_cm, rate_deg_per_sec);
    }

    // Start circular navigation at specified position
    bool start_circle_at_position(const Vector3f &center_neu_cm, 
                                 float radius_cm, 
                                 float rate_deg_per_sec = 10.0f)
    {
        // Validate parameters
        if (radius_cm < 100.0f || radius_cm > 200000.0f) {  // 1m to 2km
            gcs().send_text(MAV_SEVERITY_ERROR, "Circle radius out of range: %.1fm", 
                           radius_cm * 0.01f);
            return false;
        }

        if (fabsf(rate_deg_per_sec) < 1.0f || fabsf(rate_deg_per_sec) > 90.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Circle rate out of range: %.1f°/s", 
                           rate_deg_per_sec);
            return false;
        }

        // Configure circle parameters
        circle_nav.set_radius_cm(radius_cm);
        circle_nav.set_rate(rate_deg_per_sec);

        // Initialize circle navigation
        circle_nav.init();

        // Set circle center
        circle_center_neu_cm = center_neu_cm;
        circle_nav.set_center_NEU_cm(center_neu_cm);

        circle_active = true;

        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Circle navigation started: radius=%.1fm, rate=%.1f°/s", 
                       radius_cm * 0.01f, rate_deg_per_sec);
        return true;
    }

    // Update circle navigation - call at main loop rate
    void update()
    {
        if (!circle_active) {
            return;
        }

        // Update circle navigation
        circle_nav.update();

        // Monitor circle progress
        static uint32_t last_status_ms = 0;
        uint32_t now = AP_HAL::millis();
        if (now - last_status_ms > 5000) {  // Every 5 seconds
            float angle_deg = circle_nav.get_angle_deg();
            float radius_m = circle_nav.get_radius_cm() * 0.01f;
            
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Circle: angle=%.1f°, radius=%.1fm", 
                           angle_deg, radius_m);
            last_status_ms = now;
        }
    }

    // Stop circle navigation
    void stop_circle()
    {
        circle_active = false;
        gcs().send_text(MAV_SEVERITY_INFO, "Circle navigation stopped");
    }

    // Adjust circle parameters during flight
    bool adjust_radius(float new_radius_cm)
    {
        if (new_radius_cm < 100.0f || new_radius_cm > 200000.0f) {
            return false;
        }

        circle_nav.set_radius_cm(new_radius_cm);
        gcs().send_text(MAV_SEVERITY_INFO, "Circle radius adjusted to %.1fm", 
                       new_radius_cm * 0.01f);
        return true;
    }

    bool adjust_rate(float new_rate_deg_per_sec)
    {
        if (fabsf(new_rate_deg_per_sec) < 1.0f || fabsf(new_rate_deg_per_sec) > 90.0f) {
            return false;
        }

        circle_nav.set_rate(new_rate_deg_per_sec);
        gcs().send_text(MAV_SEVERITY_INFO, "Circle rate adjusted to %.1f°/s", 
                       new_rate_deg_per_sec);
        return true;
    }

    // Accessors
    bool is_circle_active() const { return circle_active; }
    float get_circle_progress() const { 
        return circle_nav.get_angle_deg(); 
    }
};
```

### 2. Surveillance Pattern Implementation

```cpp
/**
 * @brief Surveillance pattern using circular navigation
 * 
 * This example implements a complete surveillance pattern with multiple
 * circles at different altitudes and automatic pattern progression.
 */

class SurveillancePattern {
private:
    AC_Circle &circle_nav;
    struct SurveillanceLayer {
        float altitude_m;
        float radius_m;
        float rate_deg_per_sec;
        uint32_t duration_ms;
        bool clockwise;
    };
    
    std::vector<SurveillanceLayer> pattern_layers;
    size_t current_layer;
    uint32_t layer_start_time;
    Vector3f surveillance_center;
    bool pattern_active;

public:
    SurveillancePattern(AC_Circle &nav) : 
        circle_nav(nav), current_layer(0), pattern_active(false) {}

    // Configure multi-layer surveillance pattern
    bool setup_surveillance_pattern(const Location &center_loc)
    {
        // Convert center location to NEU coordinates
        Vector3f center_neu_cm;
        bool terrain_alt;
        if (!circle_nav.get_vector_NEU_cm(center_loc, center_neu_cm, terrain_alt)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to convert surveillance center");
            return false;
        }

        surveillance_center = center_neu_cm;

        // Define surveillance pattern layers
        pattern_layers.clear();
        
        // Layer 1: Low altitude, tight circle
        pattern_layers.push_back({
            .altitude_m = 50.0f,
            .radius_m = 100.0f,
            .rate_deg_per_sec = 15.0f,
            .duration_ms = 120000,  // 2 minutes
            .clockwise = true
        });

        // Layer 2: Medium altitude, medium circle
        pattern_layers.push_back({
            .altitude_m = 100.0f,
            .radius_m = 200.0f,
            .rate_deg_per_sec = 10.0f,
            .duration_ms = 180000,  // 3 minutes
            .clockwise = false
        });

        // Layer 3: High altitude, wide circle
        pattern_layers.push_back({
            .altitude_m = 150.0f,
            .radius_m = 300.0f,
            .rate_deg_per_sec = 8.0f,
            .duration_ms = 240000,  // 4 minutes
            .clockwise = true
        });

        current_layer = 0;
        gcs().send_text(MAV_SEVERITY_INFO, "Surveillance pattern configured: %u layers", 
                       (unsigned)pattern_layers.size());
        return true;
    }

    // Start surveillance pattern execution
    bool start_pattern()
    {
        if (pattern_layers.empty()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "No surveillance pattern configured");
            return false;
        }

        current_layer = 0;
        return start_current_layer();
    }

    // Update surveillance pattern - call at main loop rate
    void update()
    {
        if (!pattern_active) {
            return;
        }

        // Update circle navigation
        circle_nav.update();

        // Check for layer completion
        uint32_t elapsed = AP_HAL::millis() - layer_start_time;
        if (elapsed >= pattern_layers[current_layer].duration_ms) {
            advance_to_next_layer();
        }

        // Log progress every 30 seconds
        static uint32_t last_log_ms = 0;
        uint32_t now = AP_HAL::millis();
        if (now - last_log_ms > 30000) {
            log_surveillance_status();
            last_log_ms = now;
        }
    }

private:
    bool start_current_layer()
    {
        if (current_layer >= pattern_layers.size()) {
            gcs().send_text(MAV_SEVERITY_INFO, "Surveillance pattern complete");
            pattern_active = false;
            return false;
        }

        const SurveillanceLayer &layer = pattern_layers[current_layer];

        // Calculate circle center with altitude offset
        Vector3f layer_center = surveillance_center;
        layer_center.z += layer.altitude_m * 100.0f;  // Convert to cm

        // Configure circle parameters
        float radius_cm = layer.radius_m * 100.0f;
        float rate = layer.clockwise ? layer.rate_deg_per_sec : -layer.rate_deg_per_sec;

        circle_nav.set_radius_cm(radius_cm);
        circle_nav.set_rate(rate);
        circle_nav.set_center_NEU_cm(layer_center);
        circle_nav.init();

        layer_start_time = AP_HAL::millis();
        pattern_active = true;

        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Starting layer %u: alt=%.0fm, radius=%.0fm, rate=%.1f°/s", 
                       (unsigned)(current_layer + 1), 
                       layer.altitude_m, 
                       layer.radius_m, 
                       layer.rate_deg_per_sec);
        return true;
    }

    void advance_to_next_layer()
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Layer %u complete", 
                       (unsigned)(current_layer + 1));

        current_layer++;
        if (current_layer >= pattern_layers.size()) {
            gcs().send_text(MAV_SEVERITY_INFO, "All surveillance layers complete");
            pattern_active = false;
        } else {
            start_current_layer();
        }
    }

    void log_surveillance_status()
    {
        if (!pattern_active) return;

        const SurveillanceLayer &layer = pattern_layers[current_layer];
        uint32_t elapsed = AP_HAL::millis() - layer_start_time;
        float progress = (float)elapsed / layer.duration_ms * 100.0f;
        float angle = circle_nav.get_angle_deg();

        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Layer %u: %.1f%% complete, angle %.1f°", 
                       (unsigned)(current_layer + 1), progress, angle);
    }

public:
    // Pattern control
    void stop_pattern() { pattern_active = false; }
    bool is_pattern_active() const { return pattern_active; }
    size_t get_current_layer() const { return current_layer; }
    float get_pattern_progress() const 
    {
        if (!pattern_active || pattern_layers.empty()) return 0.0f;
        return (float)current_layer / pattern_layers.size() * 100.0f;
    }
};
```

## Loiter Examples

### 1. Basic Position Hold

```cpp
/**
 * @brief Basic position hold implementation using AC_Loiter
 * 
 * This example demonstrates station-keeping capabilities with pilot
 * input processing and wind compensation.
 */

class PositionHold {
private:
    AC_Loiter &loiter;
    Vector3f hold_position_neu_cm;
    bool position_hold_active;

public:
    PositionHold(AC_Loiter &loiter_control) : 
        loiter(loiter_control), position_hold_active(false) {}

    // Initialize position hold at current location
    bool start_position_hold()
    {
        // Get current position
        Vector3f current_pos;
        if (!AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Position estimate unavailable");
            return false;
        }

        // Convert to centimeters
        hold_position_neu_cm = current_pos * 100.0f;

        // Initialize loiter controller
        loiter.init_target();
        
        position_hold_active = true;
        gcs().send_text(MAV_SEVERITY_INFO, "Position hold started");
        return true;
    }

    // Update position hold with pilot input processing
    void update_position_hold(float pilot_roll_cd, float pilot_pitch_cd)
    {
        if (!position_hold_active) {
            return;
        }

        // Process pilot inputs for position adjustments
        // Roll/pitch inputs command accelerations, not direct position changes
        const float pilot_accel_fwd_cms = pilot_pitch_cd * 0.01f;  // Convert centidegrees
        const float pilot_accel_right_cms = pilot_roll_cd * 0.01f;

        // Update loiter controller with pilot inputs
        loiter.update(pilot_accel_fwd_cms, pilot_accel_right_cms);

        // Monitor position drift
        monitor_position_drift();
    }

    // Stop position hold
    void stop_position_hold()
    {
        position_hold_active = false;
        gcs().send_text(MAV_SEVERITY_INFO, "Position hold stopped");
    }

private:
    void monitor_position_drift()
    {
        // Get current position
        Vector3f current_pos;
        if (!AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
            return;
        }

        Vector3f current_pos_cm = current_pos * 100.0f;
        Vector3f drift_cm = current_pos_cm - hold_position_neu_cm;
        float drift_horizontal_cm = Vector2f(drift_cm.x, drift_cm.y).length();

        // Log excessive drift
        static uint32_t last_drift_warning = 0;
        if (drift_horizontal_cm > 500.0f) {  // 5 meter drift threshold
            uint32_t now = AP_HAL::millis();
            if (now - last_drift_warning > 10000) {  // Every 10 seconds
                gcs().send_text(MAV_SEVERITY_WARNING, 
                               "Position drift: %.1fm", drift_horizontal_cm * 0.01f);
                last_drift_warning = now;
            }
        }
    }

public:
    // Accessors
    bool is_position_hold_active() const { return position_hold_active; }
    Vector3f get_hold_position() const { return hold_position_neu_cm; }
};
```

### 2. Precision Landing Approach

```cpp
/**
 * @brief Precision landing approach using loiter controller
 * 
 * This example demonstrates using the loiter controller for precision
 * landing operations with reduced sensitivity and gentle corrections.
 */

class PrecisionLanding {
private:
    AC_Loiter &loiter;
    Vector3f landing_target_neu_cm;
    bool approach_active;
    enum ApproachPhase {
        PHASE_APPROACH,    // Initial approach to landing area
        PHASE_PRECISION,   // Precision positioning over target
        PHASE_FINAL        // Final descent with minimal corrections
    } current_phase;

public:
    PrecisionLanding(AC_Loiter &loiter_control) : 
        loiter(loiter_control), approach_active(false), current_phase(PHASE_APPROACH) {}

    // Start precision landing approach
    bool start_precision_approach(const Vector3f &landing_target_neu_cm)
    {
        this->landing_target_neu_cm = landing_target_neu_cm;

        // Configure loiter for gentle landing approach
        configure_for_landing();

        // Initialize loiter at landing target
        loiter.init_target(landing_target_neu_cm);

        approach_active = true;
        current_phase = PHASE_APPROACH;

        gcs().send_text(MAV_SEVERITY_INFO, "Precision landing approach started");
        return true;
    }

    // Update precision landing - call at main loop rate
    void update_precision_landing(const Vector3f &current_target_offset_cm = Vector3f())
    {
        if (!approach_active) {
            return;
        }

        // Apply target offset if provided (e.g., from precision landing system)
        Vector3f adjusted_target = landing_target_neu_cm + current_target_offset_cm;

        // Update approach phase based on conditions
        update_approach_phase(adjusted_target);

        // Process approach based on current phase
        switch (current_phase) {
        case PHASE_APPROACH:
            update_approach_phase_navigation(adjusted_target);
            break;
        case PHASE_PRECISION:
            update_precision_phase_navigation(adjusted_target);
            break;
        case PHASE_FINAL:
            update_final_phase_navigation(adjusted_target);
            break;
        }
    }

private:
    void configure_for_landing()
    {
        // Reduce maximum lean angles for gentle approach
        loiter.set_max_speed(300.0f);  // 3 m/s maximum speed
        loiter.set_max_accel(150.0f);  // 1.5 m/s² maximum acceleration

        gcs().send_text(MAV_SEVERITY_INFO, "Loiter configured for landing approach");
    }

    void update_approach_phase(const Vector3f &target_neu_cm)
    {
        Vector3f current_pos;
        if (!AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
            return;
        }

        Vector3f current_pos_cm = current_pos * 100.0f;
        float horizontal_distance = Vector2f(current_pos_cm.x - target_neu_cm.x,
                                           current_pos_cm.y - target_neu_cm.y).length();
        float altitude_agl = current_pos_cm.z;  // Assuming terrain-relative

        // Phase transition logic
        if (current_phase == PHASE_APPROACH && horizontal_distance < 300.0f) {
            current_phase = PHASE_PRECISION;
            gcs().send_text(MAV_SEVERITY_INFO, "Entering precision phase");
        } else if (current_phase == PHASE_PRECISION && 
                  horizontal_distance < 100.0f && altitude_agl < 1000.0f) {
            current_phase = PHASE_FINAL;
            gcs().send_text(MAV_SEVERITY_INFO, "Entering final approach phase");
        }
    }

    void update_approach_phase_navigation(const Vector3f &target_neu_cm)
    {
        // Normal loiter operation with standard responsiveness
        loiter.update(0.0f, 0.0f);  // No pilot input during approach
    }

    void update_precision_phase_navigation(const Vector3f &target_neu_cm)
    {
        // Increase position accuracy, reduce speed
        loiter.set_max_speed(150.0f);  // 1.5 m/s for precision

        // Calculate small corrections toward target
        Vector3f current_pos;
        AP::ahrs().get_relative_position_NEU_origin(current_pos);
        Vector3f current_pos_cm = current_pos * 100.0f;
        
        Vector3f position_error = target_neu_cm - current_pos_cm;
        
        // Apply gentle corrections
        float correction_fwd = constrain_float(position_error.x * 0.002f, -50.0f, 50.0f);
        float correction_right = constrain_float(position_error.y * 0.002f, -50.0f, 50.0f);

        loiter.update(correction_fwd, correction_right);
    }

    void update_final_phase_navigation(const Vector3f &target_neu_cm)
    {
        // Minimal corrections for final descent
        loiter.set_max_speed(50.0f);   // 0.5 m/s for final approach
        loiter.set_max_accel(50.0f);   // 0.5 m/s² for gentle corrections

        // Very gentle position corrections
        Vector3f current_pos;
        AP::ahrs().get_relative_position_NEU_origin(current_pos);
        Vector3f current_pos_cm = current_pos * 100.0f;
        
        Vector3f position_error = target_neu_cm - current_pos_cm;
        
        // Minimal corrections to avoid oscillation during landing
        float correction_fwd = constrain_float(position_error.x * 0.001f, -20.0f, 20.0f);
        float correction_right = constrain_float(position_error.y * 0.001f, -20.0f, 20.0f);

        loiter.update(correction_fwd, correction_right);
    }

public:
    // Landing approach control
    void abort_approach() 
    { 
        approach_active = false; 
        gcs().send_text(MAV_SEVERITY_INFO, "Precision landing approach aborted");
    }

    // Status accessors
    bool is_approach_active() const { return approach_active; }
    ApproachPhase get_current_phase() const { return current_phase; }
    
    float get_distance_to_target() const
    {
        Vector3f current_pos;
        if (!AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
            return -1.0f;  // Invalid
        }
        
        Vector3f current_pos_cm = current_pos * 100.0f;
        return Vector2f(current_pos_cm.x - landing_target_neu_cm.x,
                       current_pos_cm.y - landing_target_neu_cm.y).length() * 0.01f;
    }
};
```

## Advanced Usage

### 1. Spline Navigation

```cpp
/**
 * @brief Advanced spline navigation for smooth curved flight paths
 * 
 * This example demonstrates using spline navigation to create smooth,
 * curved flight paths between waypoints for efficient navigation.
 */

class SplineNavigation {
private:
    AC_WPNav &wp_nav;
    std::vector<Location> spline_waypoints;
    size_t current_segment;
    bool spline_navigation_active;

public:
    SplineNavigation(AC_WPNav &nav) : 
        wp_nav(nav), current_segment(0), spline_navigation_active(false) {}

    // Create spline mission from waypoints
    bool create_spline_mission(const std::vector<Location> &waypoints)
    {
        if (waypoints.size() < 3) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Spline requires minimum 3 waypoints");
            return false;
        }

        spline_waypoints = waypoints;
        current_segment = 0;

        gcs().send_text(MAV_SEVERITY_INFO, "Spline mission created: %u waypoints", 
                       (unsigned)waypoints.size());
        return true;
    }

    // Start spline navigation execution
    bool start_spline_navigation()
    {
        if (spline_waypoints.size() < 3) {
            gcs().send_text(MAV_SEVERITY_ERROR, "No spline mission loaded");
            return false;
        }

        return navigate_to_current_spline_segment();
    }

    // Update spline navigation
    void update()
    {
        if (!spline_navigation_active) {
            return;
        }

        // Update waypoint navigation
        wp_nav.update_wpnav();

        // Check for segment completion
        if (wp_nav.reached_wp_destination()) {
            advance_to_next_spline_segment();
        }
    }

private:
    bool navigate_to_current_spline_segment()
    {
        if (current_segment >= spline_waypoints.size() - 1) {
            gcs().send_text(MAV_SEVERITY_INFO, "Spline navigation complete");
            spline_navigation_active = false;
            return false;
        }

        Location current_wp = spline_waypoints[current_segment];
        Location next_wp = spline_waypoints[current_segment + 1];

        // Determine if next segment is also spline
        bool next_is_spline = (current_segment + 2) < spline_waypoints.size();

        // Set spline destination with lookahead
        if (!wp_nav.set_spline_destination_loc(current_wp, next_wp, next_is_spline)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set spline destination");
            return false;
        }

        // Provide extended lookahead if available
        if (next_is_spline && (current_segment + 2) < spline_waypoints.size()) {
            Location next_next_wp = spline_waypoints[current_segment + 2];
            bool next_next_is_spline = (current_segment + 3) < spline_waypoints.size();
            
            wp_nav.set_spline_destination_next_loc(next_wp, next_next_wp, next_next_is_spline);
        }

        spline_navigation_active = true;
        gcs().send_text(MAV_SEVERITY_INFO, "Navigating spline segment %u/%u", 
                       (unsigned)(current_segment + 1), 
                       (unsigned)(spline_waypoints.size() - 1));
        return true;
    }

    void advance_to_next_spline_segment()
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Spline segment %u complete", 
                       (unsigned)(current_segment + 1));

        current_segment++;
        
        if (current_segment >= spline_waypoints.size() - 1) {
            gcs().send_text(MAV_SEVERITY_INFO, "Spline navigation complete");
            spline_navigation_active = false;
        } else {
            navigate_to_current_spline_segment();
        }
    }

public:
    // Create curved survey pattern using splines
    bool create_curved_survey_pattern(const Location &center, 
                                    float width_m, 
                                    float height_m, 
                                    int num_curves = 4)
    {
        std::vector<Location> curve_points;
        
        // Generate smooth curved survey pattern
        for (int i = 0; i <= num_curves; i++) {
            float progress = (float)i / num_curves;
            float angle = progress * 2.0f * M_PI;
            
            // Create elliptical pattern
            float offset_north = width_m * 0.5f * cosf(angle);
            float offset_east = height_m * 0.5f * sinf(angle);
            
            Location curve_point = center;
            curve_point.offset(offset_north, offset_east);
            
            curve_points.push_back(curve_point);
        }

        return create_spline_mission(curve_points);
    }

    // Status accessors
    bool is_spline_active() const { return spline_navigation_active; }
    size_t get_current_segment() const { return current_segment; }
    float get_spline_progress() const 
    {
        if (spline_waypoints.empty()) return 0.0f;
        return (float)current_segment / (spline_waypoints.size() - 1) * 100.0f;
    }
};
```

### 2. Terrain Following Navigation

```cpp
/**
 * @brief Terrain following navigation implementation
 * 
 * This example demonstrates altitude-above-terrain navigation using
 * both rangefinder and terrain database sources.
 */

class TerrainFollowing {
private:
    AC_WPNav &wp_nav;
    float target_altitude_above_terrain_m;
    bool terrain_following_active;

public:
    TerrainFollowing(AC_WPNav &nav) : 
        wp_nav(nav), target_altitude_above_terrain_m(50.0f), terrain_following_active(false) {}

    // Configure terrain following parameters
    bool configure_terrain_following(float altitude_above_terrain_m, 
                                   float terrain_margin_m = 10.0f)
    {
        // Validate parameters
        if (altitude_above_terrain_m < 5.0f || altitude_above_terrain_m > 500.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Invalid terrain altitude: %.1fm", 
                           altitude_above_terrain_m);
            return false;
        }

        if (terrain_margin_m < 1.0f || terrain_margin_m > 50.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Invalid terrain margin: %.1fm", 
                           terrain_margin_m);
            return false;
        }

        target_altitude_above_terrain_m = altitude_above_terrain_m;

        // Check terrain data availability
        AC_WPNav::TerrainSource terrain_source = wp_nav.get_terrain_source();
        switch (terrain_source) {
        case AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER:
            gcs().send_text(MAV_SEVERITY_INFO, "Terrain following: using rangefinder");
            break;
        case AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE:
            gcs().send_text(MAV_SEVERITY_INFO, "Terrain following: using terrain database");
            break;
        case AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE:
            gcs().send_text(MAV_SEVERITY_ERROR, "Terrain following: no terrain data available");
            return false;
        }

        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Terrain following configured: altitude=%.1fm, margin=%.1fm", 
                       altitude_above_terrain_m, terrain_margin_m);
        return true;
    }

    // Set terrain-relative waypoint destination
    bool set_terrain_waypoint(const Location &destination_loc)
    {
        // Create terrain-relative location
        Location terrain_wp = destination_loc;
        terrain_wp.set_alt_cm(target_altitude_above_terrain_m * 100, Location::AltFrame::ABOVE_TERRAIN);

        // Set waypoint with terrain following
        if (!wp_nav.set_wp_destination_loc(terrain_wp)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set terrain waypoint");
            return false;
        }

        terrain_following_active = true;
        gcs().send_text(MAV_SEVERITY_INFO, "Terrain waypoint set: %.1fm AGL", 
                       target_altitude_above_terrain_m);
        return true;
    }

    // Update terrain following navigation
    void update()
    {
        if (!terrain_following_active) {
            return;
        }

        // Update waypoint navigation
        wp_nav.update_wpnav();

        // Monitor terrain following status
        monitor_terrain_status();

        // Check for waypoint arrival
        if (wp_nav.reached_wp_destination()) {
            gcs().send_text(MAV_SEVERITY_INFO, "Terrain waypoint reached");
            terrain_following_active = false;
        }
    }

private:
    void monitor_terrain_status()
    {
        static uint32_t last_status_ms = 0;
        uint32_t now = AP_HAL::millis();
        
        if (now - last_status_ms > 5000) {  // Every 5 seconds
            // Get terrain offset if available
            float terrain_offset_cm;
            if (wp_nav.get_terrain_offset_cm(terrain_offset_cm)) {
                float terrain_altitude_m = terrain_offset_cm * 0.01f;
                
                // Get current altitude
                Vector3f current_pos;
                if (AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
                    float current_altitude_m = current_pos.z * 0.01f;
                    float agl_m = current_altitude_m - terrain_altitude_m;
                    
                    gcs().send_text(MAV_SEVERITY_INFO, 
                                   "Terrain following: %.1fm AGL (target: %.1fm)", 
                                   agl_m, target_altitude_above_terrain_m);
                }
            } else {
                gcs().send_text(MAV_SEVERITY_WARNING, "Terrain data unavailable");
            }
            
            last_status_ms = now;
        }

        // Check terrain margin
        float terrain_margin = wp_nav.get_terrain_margin_m();
        static bool margin_warning_sent = false;
        
        if (terrain_margin < 5.0f && !margin_warning_sent) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Low terrain margin: %.1fm", terrain_margin);
            margin_warning_sent = true;
        } else if (terrain_margin >= 5.0f) {
            margin_warning_sent = false;
        }
    }

public:
    // Terrain following survey pattern
    bool execute_terrain_survey(const std::vector<Location> &survey_points, 
                               float survey_altitude_agl_m)
    {
        if (survey_points.empty()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Empty survey pattern");
            return false;
        }

        // Configure for survey altitude
        target_altitude_above_terrain_m = survey_altitude_agl_m;

        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Starting terrain survey: %u points at %.1fm AGL", 
                       (unsigned)survey_points.size(), survey_altitude_agl_m);

        // Set first waypoint
        return set_terrain_waypoint(survey_points[0]);
    }

    // Emergency terrain failsafe
    void handle_terrain_failsafe()
    {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Terrain following failsafe activated");
        
        // Switch to absolute altitude mode
        terrain_following_active = false;
        
        // Get current position for emergency waypoint
        Vector3f current_pos;
        if (AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
            Vector3f emergency_pos = current_pos;
            emergency_pos.z = MAX(emergency_pos.z, 5000.0f);  // Minimum 50m altitude
            
            wp_nav.set_wp_destination_NEU_cm(emergency_pos, false);  // Absolute altitude
            gcs().send_text(MAV_SEVERITY_INFO, "Emergency altitude: %.1fm", 
                           emergency_pos.z * 0.01f);
        }
    }

    // Status accessors
    bool is_terrain_following_active() const { return terrain_following_active; }
    float get_target_altitude_agl() const { return target_altitude_above_terrain_m; }
    bool is_terrain_data_available() const 
    {
        return wp_nav.get_terrain_source() != AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE;
    }
};
```

## Integration Examples

### 1. Integration with AC_PosControl

```cpp
/**
 * @brief Integration with AC_PosControl for vehicle-specific navigation
 * 
 * This example demonstrates how to integrate AC_WPNav with the position
 * controller and customize behavior for different vehicle types.
 */

class NavigationIntegration {
private:
    AC_WPNav &wp_nav;
    AC_PosControl &pos_control;
    AC_AttitudeControl &attitude_control;

public:
    NavigationIntegration(AC_WPNav &nav, AC_PosControl &pos_ctrl, AC_AttitudeControl &att_ctrl) :
        wp_nav(nav), pos_control(pos_ctrl), attitude_control(att_ctrl) {}

    // Configure navigation for different vehicle types
    void configure_for_vehicle_type(enum VehicleType type)
    {
        switch (type) {
        case VEHICLE_MULTIROTOR:
            configure_for_multirotor();
            break;
        case VEHICLE_HELI:
            configure_for_helicopter();
            break;
        case VEHICLE_PLANE:
            configure_for_plane();
            break;
        case VEHICLE_ROVER:
            configure_for_rover();
            break;
        }
    }

private:
    void configure_for_multirotor()
    {
        // Multirotor-specific navigation configuration
        
        // Moderate speeds for precise operation
        wp_nav.set_speed_NE_cms(1000);    // 10 m/s horizontal
        wp_nav.set_speed_up_cms(500);     // 5 m/s climb
        wp_nav.set_speed_down_cms(250);   // 2.5 m/s descent

        // Configure position controller for multirotor dynamics
        pos_control.set_max_speed_accel_NE_cm(1000, 250);  // Moderate acceleration
        pos_control.set_max_speed_accel_U_cm(-250, 500, 100); // Asymmetric vertical

        // Configure attitude limits for stability
        attitude_control.lean_angle_max_cd_set(4500);  // 45° max lean

        gcs().send_text(MAV_SEVERITY_INFO, "Navigation configured for multirotor");
    }

    void configure_for_helicopter()
    {
        // Helicopter-specific configuration - more conservative
        
        // Conservative speeds for helicopter dynamics
        wp_nav.set_speed_NE_cms(800);     // 8 m/s horizontal
        wp_nav.set_speed_up_cms(300);     // 3 m/s climb
        wp_nav.set_speed_down_cms(200);   // 2 m/s descent

        // Lower accelerations for helicopter
        pos_control.set_max_speed_accel_NE_cm(800, 150);
        pos_control.set_max_speed_accel_U_cm(-200, 300, 75);

        // More conservative lean angles
        attitude_control.lean_angle_max_cd_set(3500);  // 35° max lean

        gcs().send_text(MAV_SEVERITY_INFO, "Navigation configured for helicopter");
    }

    void configure_for_plane()
    {
        // Fixed-wing specific configuration
        
        // Higher speeds for efficient fixed-wing flight
        wp_nav.set_speed_NE_cms(1500);    // 15 m/s horizontal
        wp_nav.set_speed_up_cms(400);     // 4 m/s climb
        wp_nav.set_speed_down_cms(300);   // 3 m/s descent

        // Higher accelerations acceptable for fixed-wing
        pos_control.set_max_speed_accel_NE_cm(1500, 300);

        gcs().send_text(MAV_SEVERITY_INFO, "Navigation configured for plane");
    }

    void configure_for_rover()
    {
        // Ground vehicle configuration
        
        // Moderate speeds for ground operations
        wp_nav.set_speed_NE_cms(800);     // 8 m/s ground speed
        
        // No vertical navigation for rovers
        wp_nav.set_speed_up_cms(0);
        wp_nav.set_speed_down_cms(0);

        // Ground vehicle specific acceleration
        pos_control.set_max_speed_accel_NE_cm(800, 200);

        gcs().send_text(MAV_SEVERITY_INFO, "Navigation configured for rover");
    }

public:
    // Main navigation update with vehicle integration
    void update_navigation()
    {
        // Update waypoint navigation
        wp_nav.update_wpnav();

        // Get attitude commands from position controller
        float roll_cd = wp_nav.get_roll();
        float pitch_cd = wp_nav.get_pitch();
        float yaw_cd = wp_nav.get_yaw();

        // Apply attitude commands to attitude controller
        attitude_control.input_euler_angle_roll_pitch_yaw(roll_cd, pitch_cd, yaw_cd, true);

        // Monitor integration health
        monitor_integration_health();
    }

private:
    void monitor_integration_health()
    {
        static uint32_t last_health_check = 0;
        uint32_t now = AP_HAL::millis();
        
        if (now - last_health_check > 1000) {  // Every 1 second
            // Check if controllers are responding
            if (!wp_nav.is_active()) {
                gcs().send_text(MAV_SEVERITY_WARNING, "WPNav not active");
            }

            // Check attitude control integration
            Vector3f thrust_vector = wp_nav.get_thrust_vector();
            if (thrust_vector.is_zero()) {
                gcs().send_text(MAV_SEVERITY_WARNING, "No thrust vector from navigation");
            }

            last_health_check = now;
        }
    }

public:
    enum VehicleType {
        VEHICLE_MULTIROTOR,
        VEHICLE_HELI,
        VEHICLE_PLANE,
        VEHICLE_ROVER
    };
};
```

### 2. Integration with Obstacle Avoidance

```cpp
/**
 * @brief Integration with AC_Avoid obstacle avoidance system
 * 
 * This example demonstrates integrating waypoint navigation with the
 * obstacle avoidance system for safe autonomous navigation.
 */

class ObstacleAvoidanceIntegration {
private:
    AC_WPNav &wp_nav;
    AC_Avoid &avoid;
    bool avoidance_enabled;

public:
    ObstacleAvoidanceIntegration(AC_WPNav &nav, AC_Avoid &avoidance) :
        wp_nav(nav), avoid(avoidance), avoidance_enabled(true) {}

    // Configure obstacle avoidance for navigation
    bool configure_avoidance(float margin_m = 5.0f, float backup_distance_m = 10.0f)
    {
        // Configure avoidance margins
        avoid.set_margin_cm(margin_m * 100.0f);
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Obstacle avoidance configured: margin=%.1fm", margin_m);
        return true;
    }

    // Update navigation with obstacle avoidance
    void update_navigation_with_avoidance()
    {
        // Get original navigation target
        Vector3f original_target = wp_nav.get_wp_destination_NEU_cm();

        // Apply obstacle avoidance if enabled
        if (avoidance_enabled && avoid.enabled()) {
            // Get avoidance-adjusted target
            Vector3f adjusted_target = original_target;
            
            // Let avoidance system modify the target
            avoid.adjust_velocity_NEU_cm_s(adjusted_target);

            // Check if significant avoidance occurred
            float avoidance_distance = (adjusted_target - original_target).length();
            if (avoidance_distance > 100.0f) {  // 1m threshold
                // Significant avoidance - may need to stop at next waypoint
                if (wp_nav.force_stop_at_next_wp()) {
                    gcs().send_text(MAV_SEVERITY_INFO, 
                                   "Obstacle avoidance: forced stop at next waypoint");
                }

                // Log avoidance action
                gcs().send_text(MAV_SEVERITY_INFO, 
                               "Obstacle avoided: %.1fm deviation", 
                               avoidance_distance * 0.01f);
            }
        }

        // Update waypoint navigation
        wp_nav.update_wpnav();

        // Monitor avoidance system health
        monitor_avoidance_health();
    }

    // Handle avoidance failure scenarios
    void handle_avoidance_failure()
    {
        gcs().send_text(MAV_SEVERITY_WARNING, "Obstacle avoidance failure detected");

        // Pause navigation for safety
        wp_nav.set_pause();

        // Evaluate recovery options
        if (can_backup_safely()) {
            execute_backup_maneuver();
        } else if (can_climb_over_obstacle()) {
            execute_climb_maneuver();
        } else {
            request_pilot_intervention();
        }
    }

private:
    void monitor_avoidance_health()
    {
        static uint32_t last_health_check = 0;
        uint32_t now = AP_HAL::millis();
        
        if (now - last_health_check > 2000) {  // Every 2 seconds
            // Check avoidance system status
            if (avoidance_enabled && !avoid.enabled()) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                               "Obstacle avoidance system disabled");
            }

            // Check for repeated avoidance actions (possible trapped scenario)
            static uint8_t consecutive_avoidance = 0;
            if (avoid.avoiding()) {
                consecutive_avoidance++;
                if (consecutive_avoidance > 10) {  // 20 seconds of continuous avoidance
                    gcs().send_text(MAV_SEVERITY_WARNING, 
                                   "Continuous obstacle avoidance - possible trap");
                    handle_avoidance_failure();
                    consecutive_avoidance = 0;
                }
            } else {
                consecutive_avoidance = 0;
            }

            last_health_check = now;
        }
    }

    bool can_backup_safely()
    {
        // Check if backing up is safe (simplified logic)
        // In real implementation, would check sensors behind vehicle
        return true;  // Placeholder
    }

    bool can_climb_over_obstacle()
    {
        // Check if climbing to avoid obstacle is feasible
        Vector3f current_pos;
        if (!AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
            return false;
        }

        // Check altitude constraints
        float current_altitude_m = current_pos.z * 0.01f;
        float max_safe_altitude_m = 120.0f;  // Example limit

        return (current_altitude_m + 20.0f) < max_safe_altitude_m;
    }

    void execute_backup_maneuver()
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Executing backup maneuver");
        
        // Get current position and back up 10 meters
        Vector3f current_pos;
        if (AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
            Vector3f backup_pos = current_pos;
            backup_pos.x -= 1000.0f;  // Back up 10m in X direction (North)
            
            wp_nav.set_wp_destination_NEU_cm(backup_pos, false);
            wp_nav.set_resume();
        }
    }

    void execute_climb_maneuver()
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Executing climb maneuver");
        
        // Climb 20 meters to clear obstacle
        Vector3f current_pos;
        if (AP::ahrs().get_relative_position_NEU_origin(current_pos)) {
            Vector3f climb_pos = current_pos;
            climb_pos.z += 2000.0f;  // Climb 20m
            
            wp_nav.set_wp_destination_NEU_cm(climb_pos, false);
            wp_nav.set_resume();
        }
    }

    void request_pilot_intervention()
    {
        gcs().send_text(MAV_SEVERITY_CRITICAL, 
                       "Obstacle avoidance failed - pilot intervention required");
        
        // Switch to pilot control mode
        // Implementation depends on vehicle flight mode system
    }

public:
    // Avoidance control methods
    void enable_avoidance() { avoidance_enabled = true; }
    void disable_avoidance() { avoidance_enabled = false; }
    bool is_avoidance_enabled() const { return avoidance_enabled; }
    bool is_avoiding() const { return avoid.avoiding(); }
};
```

## Parameter Configuration

### Key Navigation Parameters

```cpp
/**
 * @brief Comprehensive parameter configuration guide
 * 
 * This section explains all key parameters for optimal navigation performance
 * and provides configuration examples for different scenarios.
 */

class ParameterConfiguration {
public:
    // Core speed parameters
    struct SpeedParameters {
        float wpnav_speed_cms;      // WPNAV_SPEED: Horizontal speed (cm/s)
        float wpnav_speed_up_cms;   // WPNAV_SPEED_UP: Climb rate (cm/s)
        float wpnav_speed_down_cms; // WPNAV_SPEED_DN: Descent rate (cm/s)
        float wpnav_radius_cm;      // WPNAV_RADIUS: Waypoint radius (cm)
    };

    // Acceleration and dynamics parameters
    struct DynamicsParameters {
        float wpnav_accel_cmss;     // WPNAV_ACCEL: Horizontal acceleration (cm/s²)
        float wpnav_accel_z_cmss;   // WPNAV_ACCEL_Z: Vertical acceleration (cm/s²)
        float wpnav_accel_c_cmss;   // WPNAV_ACCEL_C: Cornering acceleration (cm/s²)
        float wpnav_jerk_msss;      // WPNAV_JERK: Jerk limiting (m/s³)
    };

    // Terrain following parameters
    struct TerrainParameters {
        uint8_t wpnav_rfnd_use;     // WPNAV_RFND_USE: Enable rangefinder (0/1)
        float wpnav_ter_margin_m;   // WPNAV_TER_MARGIN: Terrain margin (m)
    };

    // Configuration presets for different scenarios
    static SpeedParameters get_speed_config_survey()
    {
        return {
            .wpnav_speed_cms = 500,      // 5 m/s - moderate for accuracy
            .wpnav_speed_up_cms = 200,   // 2 m/s - gentle climb
            .wpnav_speed_down_cms = 150, // 1.5 m/s - controlled descent
            .wpnav_radius_cm = 300       // 3m - precise waypoint arrival
        };
    }

    static SpeedParameters get_speed_config_racing()
    {
        return {
            .wpnav_speed_cms = 2000,     // 20 m/s - high speed
            .wpnav_speed_up_cms = 800,   // 8 m/s - aggressive climb
            .wpnav_speed_down_cms = 500, // 5 m/s - fast descent
            .wpnav_radius_cm = 1000      // 10m - larger radius for speed
        };
    }

    static SpeedParameters get_speed_config_inspection()
    {
        return {
            .wpnav_speed_cms = 300,      // 3 m/s - slow for detail
            .wpnav_speed_up_cms = 100,   // 1 m/s - very gentle
            .wpnav_speed_down_cms = 100, // 1 m/s - precise control
            .wpnav_radius_cm = 150       // 1.5m - high precision
        };
    }

    static DynamicsParameters get_dynamics_config_smooth()
    {
        return {
            .wpnav_accel_cmss = 150,     // 1.5 m/s² - gentle acceleration
            .wpnav_accel_z_cmss = 75,    // 0.75 m/s² - smooth vertical
            .wpnav_accel_c_cmss = 200,   // 2 m/s² - gentle cornering
            .wpnav_jerk_msss = 3.0f      // 3 m/s³ - very smooth
        };
    }

    static DynamicsParameters get_dynamics_config_responsive()
    {
        return {
            .wpnav_accel_cmss = 400,     // 4 m/s² - quick response
            .wpnav_accel_z_cmss = 200,   // 2 m/s² - fast vertical
            .wpnav_accel_c_cmss = 600,   // 6 m/s² - sharp cornering
            .wpnav_jerk_msss = 8.0f      // 8 m/s³ - aggressive
        };
    }

    // Apply configuration to vehicle
    static void apply_speed_config(AC_WPNav &wp_nav, const SpeedParameters &config)
    {
        wp_nav.set_speed_NE_cms(config.wpnav_speed_cms);
        wp_nav.set_speed_up_cms(config.wpnav_speed_up_cms);
        wp_nav.set_speed_down_cms(config.wpnav_speed_down_cms);
        
        // Note: Radius requires parameter system access
        // wp_nav._wp_radius_cm.set_and_save(config.wpnav_radius_cm);
    }
};

// Parameter validation and safety checking
class ParameterValidator {
public:
    static bool validate_speed_parameters(const ParameterConfiguration::SpeedParameters &params)
    {
        // Check horizontal speed limits
        if (params.wpnav_speed_cms < 10.0f || params.wpnav_speed_cms > 3000.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Invalid horizontal speed: %.1fm/s", 
                           params.wpnav_speed_cms * 0.01f);
            return false;
        }

        // Check vertical speed limits
        if (params.wpnav_speed_up_cms < 10.0f || params.wpnav_speed_up_cms > 1000.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Invalid climb speed: %.1fm/s", 
                           params.wpnav_speed_up_cms * 0.01f);
            return false;
        }

        if (params.wpnav_speed_down_cms < 10.0f || params.wpnav_speed_down_cms > 1000.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Invalid descent speed: %.1fm/s", 
                           params.wpnav_speed_down_cms * 0.01f);
            return false;
        }

        // Check waypoint radius
        if (params.wpnav_radius_cm < 50.0f || params.wpnav_radius_cm > 5000.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Invalid waypoint radius: %.1fm", 
                           params.wpnav_radius_cm * 0.01f);
            return false;
        }

        return true;
    }

    static bool validate_dynamics_parameters(const ParameterConfiguration::DynamicsParameters &params)
    {
        // Check acceleration limits
        if (params.wpnav_accel_cmss < 50.0f || params.wpnav_accel_cmss > 1000.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Invalid horizontal acceleration: %.1fm/s²", 
                           params.wpnav_accel_cmss * 0.01f);
            return false;
        }

        if (params.wpnav_accel_z_cmss < 20.0f || params.wpnav_accel_z_cmss > 500.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Invalid vertical acceleration: %.1fm/s²", 
                           params.wpnav_accel_z_cmss * 0.01f);
            return false;
        }

        // Check jerk limits
        if (params.wpnav_jerk_msss < 1.0f || params.wpnav_jerk_msss > 20.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "Invalid jerk limit: %.1fm/s³", 
                           params.wpnav_jerk_msss);
            return false;
        }

        return true;
    }
};
```

## Troubleshooting Guide

### Common Issues and Solutions

```cpp
/**
 * @brief Comprehensive troubleshooting guide for navigation issues
 * 
 * This section provides diagnostic procedures and solutions for common
 * navigation problems encountered in field operations.
 */

class NavigationDiagnostics {
public:
    // Navigation health check system
    struct HealthStatus {
        bool navigation_active;
        bool gps_healthy;
        bool position_estimate_valid;
        bool terrain_data_available;
        float crosstrack_error_m;
        float distance_to_waypoint_m;
        uint32_t time_since_last_update_ms;
    };

    static HealthStatus get_navigation_health(AC_WPNav &wp_nav)
    {
        HealthStatus status = {};

        // Check navigation system status
        status.navigation_active = wp_nav.is_active();
        
        // Check GPS health
        const AP_GPS &gps = AP::gps();
        status.gps_healthy = gps.status() >= AP_GPS::GPS_OK_FIX_3D;

        // Check position estimate
        Vector3f pos;
        status.position_estimate_valid = AP::ahrs().get_relative_position_NEU_origin(pos);

        // Check terrain data
        status.terrain_data_available = 
            wp_nav.get_terrain_source() != AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE;

        // Get navigation metrics
        status.crosstrack_error_m = wp_nav.crosstrack_error();
        status.distance_to_waypoint_m = wp_nav.get_wp_distance_to_destination_cm() * 0.01f;

        return status;
    }

    // Common navigation issues and diagnostics
    enum NavigationIssue {
        ISSUE_WAYPOINT_NOT_REACHED,
        ISSUE_HIGH_CROSSTRACK_ERROR,
        ISSUE_NAVIGATION_OSCILLATION,
        ISSUE_SLOW_PROGRESS,
        ISSUE_TERRAIN_FOLLOWING_FAILURE
    };

    static void diagnose_navigation_issue(NavigationIssue issue, AC_WPNav &wp_nav)
    {
        switch (issue) {
        case ISSUE_WAYPOINT_NOT_REACHED:
            diagnose_waypoint_arrival_issue(wp_nav);
            break;
        case ISSUE_HIGH_CROSSTRACK_ERROR:
            diagnose_crosstrack_issue(wp_nav);
            break;
        case ISSUE_NAVIGATION_OSCILLATION:
            diagnose_oscillation_issue(wp_nav);
            break;
        case ISSUE_SLOW_PROGRESS:
            diagnose_slow_progress_issue(wp_nav);
            break;
        case ISSUE_TERRAIN_FOLLOWING_FAILURE:
            diagnose_terrain_issue(wp_nav);
            break;
        }
    }

private:
    static void diagnose_waypoint_arrival_issue(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Diagnosing waypoint arrival issue...");

        float distance_cm = wp_nav.get_wp_distance_to_destination_cm();
        float radius_cm = wp_nav.get_wp_radius_cm();

        gcs().send_text(MAV_SEVERITY_INFO, "Distance to WP: %.1fm, Radius: %.1fm", 
                       distance_cm * 0.01f, radius_cm * 0.01f);

        // Check if radius is too small
        if (radius_cm < 100.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Waypoint radius may be too small (%.1fm)", 
                           radius_cm * 0.01f);
            gcs().send_text(MAV_SEVERITY_INFO, "Try increasing WPNAV_RADIUS parameter");
        }

        // Check GPS accuracy
        const AP_GPS &gps = AP::gps();
        if (gps.get_hacc() > radius_cm * 0.01f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "GPS accuracy (%.1fm) worse than waypoint radius", 
                           gps.get_hacc());
        }

        // Check for wind effects
        Vector3f velocity;
        if (AP::ahrs().get_velocity_NEU(velocity)) {
            float ground_speed = Vector2f(velocity.x, velocity.y).length();
            if (ground_speed > wp_nav.get_default_speed_NE_cms() * 0.01f * 1.2f) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                               "High ground speed detected - possible wind issue");
            }
        }
    }

    static void diagnose_crosstrack_issue(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Diagnosing crosstrack error...");

        float crosstrack = wp_nav.crosstrack_error();
        gcs().send_text(MAV_SEVERITY_INFO, "Crosstrack error: %.1fm", crosstrack);

        if (crosstrack > 5.0f) {
            // Check PID tuning
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "High crosstrack error - check position controller tuning");
            
            // Check wind conditions
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Consider reducing speed in windy conditions");
            
            // Check acceleration limits
            float accel = wp_nav.get_wp_acceleration_cmss();
            if (accel < 100.0f) {
                gcs().send_text(MAV_SEVERITY_INFO, 
                               "Low acceleration limit (%.1fm/s²) may cause tracking errors", 
                               accel * 0.01f);
            }
        }
    }

    static void diagnose_oscillation_issue(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Diagnosing navigation oscillation...");

        // Check for excessive jerk settings
        // Note: Would need access to jerk parameter
        gcs().send_text(MAV_SEVERITY_INFO, "Check WPNAV_JERK parameter - reduce if > 10");
        
        // Check acceleration settings
        float accel = wp_nav.get_wp_acceleration_cmss();
        if (accel > 500.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "High acceleration (%.1fm/s²) may cause oscillation", 
                           accel * 0.01f);
        }

        // Check for attitude controller issues
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Verify attitude controller tuning (PSC_* parameters)");
    }

    static void diagnose_slow_progress_issue(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Diagnosing slow navigation progress...");

        float speed = wp_nav.get_default_speed_NE_cms();
        gcs().send_text(MAV_SEVERITY_INFO, "Configured speed: %.1fm/s", speed * 0.01f);

        // Check speed configuration
        if (speed < 200.0f) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Speed may be too low - consider increasing WPNAV_SPEED");
        }

        // Check acceleration limits
        float accel = wp_nav.get_wp_acceleration_cmss();
        if (accel < 100.0f) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Low acceleration limit may cause slow response");
        }

        // Check for wind resistance
        Vector3f velocity;
        if (AP::ahrs().get_velocity_NEU(velocity)) {
            float actual_speed = Vector2f(velocity.x, velocity.y).length();
            float speed_ratio = actual_speed / (speed * 0.01f);
            
            if (speed_ratio < 0.7f) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                               "Actual speed (%.1fm/s) much lower than target - check wind/power", 
                               actual_speed);
            }
        }
    }

    static void diagnose_terrain_issue(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Diagnosing terrain following issue...");

        AC_WPNav::TerrainSource source = wp_nav.get_terrain_source();
        switch (source) {
        case AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE:
            gcs().send_text(MAV_SEVERITY_ERROR, "No terrain data available");
            gcs().send_text(MAV_SEVERITY_INFO, "Check WPNAV_RFND_USE and terrain database");
            break;
            
        case AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER:
            gcs().send_text(MAV_SEVERITY_INFO, "Using rangefinder for terrain data");
            if (!wp_nav.rangefinder_used_and_healthy()) {
                gcs().send_text(MAV_SEVERITY_WARNING, "Rangefinder unhealthy");
            }
            break;
            
        case AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE:
            gcs().send_text(MAV_SEVERITY_INFO, "Using terrain database");
            break;
        }

        float terrain_margin = wp_nav.get_terrain_margin_m();
        gcs().send_text(MAV_SEVERITY_INFO, "Terrain margin: %.1fm", terrain_margin);
        
        if (terrain_margin < 5.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Low terrain margin - consider increasing WPNAV_TER_MARGIN");
        }
    }

public:
    // Automatic health monitoring and alerting
    static void monitor_navigation_health(AC_WPNav &wp_nav)
    {
        static uint32_t last_health_check = 0;
        uint32_t now = AP_HAL::millis();
        
        if (now - last_health_check > 5000) {  // Every 5 seconds
            HealthStatus health = get_navigation_health(wp_nav);
            
            // Check for issues and provide guidance
            if (!health.navigation_active && wp_nav.reached_wp_destination()) {
                // Navigation completed normally
            } else if (!health.navigation_active) {
                gcs().send_text(MAV_SEVERITY_WARNING, "Navigation inactive");
            }

            if (health.crosstrack_error_m > 10.0f) {
                diagnose_navigation_issue(ISSUE_HIGH_CROSSTRACK_ERROR, wp_nav);
            }

            if (health.distance_to_waypoint_m < 2.0f && !wp_nav.reached_wp_destination()) {
                diagnose_navigation_issue(ISSUE_WAYPOINT_NOT_REACHED, wp_nav);
            }

            last_health_check = now;
        }
    }
};
```

## Performance Optimization

### 1. Navigation Performance Tuning

```cpp
/**
 * @brief Navigation performance optimization techniques
 * 
 * This section provides guidance for optimizing navigation performance
 * for different mission requirements and vehicle characteristics.
 */

class PerformanceOptimization {
public:
    // Performance optimization profiles
    enum OptimizationProfile {
        PROFILE_SPEED,          // Optimize for maximum speed
        PROFILE_ACCURACY,       // Optimize for maximum accuracy
        PROFILE_EFFICIENCY,     // Optimize for energy efficiency
        PROFILE_SMOOTHNESS      // Optimize for passenger comfort
    };

    static void optimize_for_profile(AC_WPNav &wp_nav, OptimizationProfile profile)
    {
        switch (profile) {
        case PROFILE_SPEED:
            optimize_for_speed(wp_nav);
            break;
        case PROFILE_ACCURACY:
            optimize_for_accuracy(wp_nav);
            break;
        case PROFILE_EFFICIENCY:
            optimize_for_efficiency(wp_nav);
            break;
        case PROFILE_SMOOTHNESS:
            optimize_for_smoothness(wp_nav);
            break;
        }
    }

private:
    static void optimize_for_speed(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Optimizing navigation for speed");

        // Increase speeds to vehicle limits
        wp_nav.set_speed_NE_cms(2000);      // 20 m/s horizontal
        wp_nav.set_speed_up_cms(800);       // 8 m/s climb
        wp_nav.set_speed_down_cms(600);     // 6 m/s descent

        // Increase accelerations for quick response
        // Note: Would need parameter system access
        // wp_nav._wp_accel_cmss.set(500);        // 5 m/s² horizontal
        // wp_nav._wp_accel_z_cmss.set(250);      // 2.5 m/s² vertical
        // wp_nav._wp_accel_c_cmss.set(750);      // 7.5 m/s² cornering

        // Larger waypoint radius for high-speed flight
        // wp_nav._wp_radius_cm.set(1500);        // 15m radius

        // Higher jerk for aggressive trajectories
        // wp_nav._wp_jerk_msss.set(10.0f);       // 10 m/s³ jerk

        gcs().send_text(MAV_SEVERITY_INFO, "Speed optimization complete");
    }

    static void optimize_for_accuracy(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Optimizing navigation for accuracy");

        // Moderate speeds for precise control
        wp_nav.set_speed_NE_cms(500);       // 5 m/s horizontal
        wp_nav.set_speed_up_cms(200);       // 2 m/s climb
        wp_nav.set_speed_down_cms(150);     // 1.5 m/s descent

        // Conservative accelerations for stability
        // wp_nav._wp_accel_cmss.set(150);        // 1.5 m/s² horizontal
        // wp_nav._wp_accel_z_cmss.set(75);       // 0.75 m/s² vertical
        // wp_nav._wp_accel_c_cmss.set(200);      // 2 m/s² cornering

        // Tight waypoint radius for precision
        // wp_nav._wp_radius_cm.set(100);         // 1m radius

        // Low jerk for smooth control
        // wp_nav._wp_jerk_msss.set(3.0f);        // 3 m/s³ jerk

        gcs().send_text(MAV_SEVERITY_INFO, "Accuracy optimization complete");
    }

    static void optimize_for_efficiency(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Optimizing navigation for efficiency");

        // Moderate speeds to balance time and energy
        wp_nav.set_speed_NE_cms(800);       // 8 m/s horizontal
        wp_nav.set_speed_up_cms(300);       // 3 m/s climb
        wp_nav.set_speed_down_cms(200);     // 2 m/s descent

        // Balanced accelerations
        // wp_nav._wp_accel_cmss.set(200);        // 2 m/s² horizontal
        // wp_nav._wp_accel_z_cmss.set(100);      // 1 m/s² vertical
        // wp_nav._wp_accel_c_cmss.set(300);      // 3 m/s² cornering

        // Moderate waypoint radius
        // wp_nav._wp_radius_cm.set(500);         // 5m radius

        // Balanced jerk for efficiency
        // wp_nav._wp_jerk_msss.set(5.0f);        // 5 m/s³ jerk

        gcs().send_text(MAV_SEVERITY_INFO, "Efficiency optimization complete");
    }

    static void optimize_for_smoothness(AC_WPNav &wp_nav)
    {
        gcs().send_text(MAV_SEVERITY_INFO, "Optimizing navigation for smoothness");

        // Conservative speeds for comfort
        wp_nav.set_speed_NE_cms(600);       // 6 m/s horizontal
        wp_nav.set_speed_up_cms(250);       // 2.5 m/s climb
        wp_nav.set_speed_down_cms(200);     // 2 m/s descent

        // Low accelerations for gentle motion
        // wp_nav._wp_accel_cmss.set(100);        // 1 m/s² horizontal
        // wp_nav._wp_accel_z_cmss.set(50);       // 0.5 m/s² vertical
        // wp_nav._wp_accel_c_cmss.set(150);      // 1.5 m/s² cornering

        // Standard waypoint radius
        // wp_nav._wp_radius_cm.set(300);         // 3m radius

        // Very low jerk for maximum smoothness
        // wp_nav._wp_jerk_msss.set(2.0f);        // 2 m/s³ jerk

        gcs().send_text(MAV_SEVERITY_INFO, "Smoothness optimization complete");
    }

public:
    // Dynamic performance adjustment based on conditions
    static void adjust_performance_for_conditions(AC_WPNav &wp_nav, 
                                                 float wind_speed_ms, 
                                                 float battery_remaining_pct)
    {
        // Adjust for wind conditions
        if (wind_speed_ms > 10.0f) {
            // High wind - reduce speeds and increase tracking
            float wind_factor = constrain_float(10.0f / wind_speed_ms, 0.5f, 1.0f);
            float current_speed = wp_nav.get_default_speed_NE_cms();
            wp_nav.set_speed_NE_cms(current_speed * wind_factor);
            
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Speed reduced %.0f%% for wind (%.1fm/s)", 
                           (1.0f - wind_factor) * 100.0f, wind_speed_ms);
        }

        // Adjust for battery level
        if (battery_remaining_pct < 30.0f) {
            // Low battery - optimize for efficiency/RTL
            optimize_for_efficiency(wp_nav);
            gcs().send_text(MAV_SEVERITY_INFO, "Performance optimized for low battery");
        } else if (battery_remaining_pct > 80.0f) {
            // High battery - can use higher performance
            optimize_for_speed(wp_nav);
        }
    }

    // Real-time performance monitoring
    struct PerformanceMetrics {
        float average_speed_ms;
        float average_crosstrack_error_m;
        float trajectory_efficiency_pct;
        uint32_t waypoint_completion_time_ms;
    };

    static PerformanceMetrics calculate_performance_metrics(AC_WPNav &wp_nav)
    {
        PerformanceMetrics metrics = {};

        // Calculate average speed
        Vector3f velocity;
        if (AP::ahrs().get_velocity_NEU(velocity)) {
            metrics.average_speed_ms = Vector2f(velocity.x, velocity.y).length();
        }

        // Get crosstrack error
        metrics.average_crosstrack_error_m = wp_nav.crosstrack_error();

        // Calculate trajectory efficiency (simplified)
        float direct_distance = wp_nav.get_wp_distance_to_destination_cm();
        // In real implementation, would track actual path distance
        metrics.trajectory_efficiency_pct = 85.0f;  // Placeholder

        return metrics;
    }

    // Performance reporting
    static void log_performance_metrics(const PerformanceMetrics &metrics)
    {
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Nav Performance: Speed=%.1fm/s, XTrack=%.1fm, Eff=%.0f%%", 
                       metrics.average_speed_ms, 
                       metrics.average_crosstrack_error_m, 
                       metrics.trajectory_efficiency_pct);
    }
};
```

## Mission Planning Examples

### 1. Survey Pattern Generation

```cpp
/**
 * @brief Automated survey pattern generation for mapping missions
 * 
 * This example demonstrates creating systematic survey patterns using
 * the waypoint navigation system for aerial mapping and surveying.
 */

class SurveyPatternGenerator {
private:
    AC_WPNav &wp_nav;
    std::vector<Location> survey_waypoints;
    
    struct SurveyParameters {
        Location survey_area_center;
        float area_width_m;
        float area_length_m;
        float line_spacing_m;
        float survey_altitude_m;
        bool use_terrain_following;
        float overlap_percent;
    };

public:
    SurveyPatternGenerator(AC_WPNav &nav) : wp_nav(nav) {}

    // Generate grid survey pattern
    bool generate_grid_survey(const SurveyParameters &params)
    {
        survey_waypoints.clear();

        // Calculate number of survey lines
        int num_lines = (int)(params.area_width_m / params.line_spacing_m) + 1;
        
        // Generate waypoints for each survey line
        for (int line = 0; line < num_lines; line++) {
            float line_offset = (line - num_lines/2.0f) * params.line_spacing_m;
            bool reverse_line = (line % 2 == 1);  // Alternate direction
            
            generate_survey_line(params, line_offset, reverse_line);
        }

        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Generated grid survey: %u waypoints, %d lines", 
                       (unsigned)survey_waypoints.size(), num_lines);
        return !survey_waypoints.empty();
    }

    // Generate corridor survey pattern
    bool generate_corridor_survey(const Location &start_point, 
                                const Location &end_point,
                                float corridor_width_m,
                                float line_spacing_m,
                                float altitude_m)
    {
        survey_waypoints.clear();

        // Calculate corridor parameters
        float bearing_rad = start_point.get_bearing_to(end_point);
        float distance_m = start_point.get_distance(end_point);
        
        int num_lines = (int)(corridor_width_m / line_spacing_m) + 1;
        
        // Generate parallel survey lines
        for (int line = 0; line < num_lines; line++) {
            float cross_track_offset = (line - num_lines/2.0f) * line_spacing_m;
            
            // Calculate line start and end points
            Location line_start = start_point;
            Location line_end = end_point;
            
            // Offset perpendicular to corridor bearing
            line_start.offset_bearing(bearing_rad + M_PI_2, cross_track_offset);
            line_end.offset_bearing(bearing_rad + M_PI_2, cross_track_offset);
            
            // Set altitude
            line_start.set_alt_cm(altitude_m * 100, Location::AltFrame::ABOVE_TERRAIN);
            line_end.set_alt_cm(altitude_m * 100, Location::AltFrame::ABOVE_TERRAIN);
            
            // Add waypoints (reverse every other line)
            if (line % 2 == 0) {
                survey_waypoints.push_back(line_start);
                survey_waypoints.push_back(line_end);
            } else {
                survey_waypoints.push_back(line_end);
                survey_waypoints.push_back(line_start);
            }
        }

        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Generated corridor survey: %.0fm long, %.0fm wide, %u waypoints", 
                       distance_m, corridor_width_m, (unsigned)survey_waypoints.size());
        return true;
    }

    // Execute survey mission
    bool execute_survey()
    {
        if (survey_waypoints.empty()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "No survey pattern generated");
            return false;
        }

        // Configure navigation for survey operations
        configure_for_survey();

        // Start survey execution
        current_survey_waypoint = 0;
        return navigate_to_current_survey_waypoint();
    }

    // Update survey execution
    void update_survey()
    {
        if (current_survey_waypoint >= survey_waypoints.size()) {
            return;  // Survey complete
        }

        // Update navigation
        wp_nav.update_wpnav();

        // Check for waypoint arrival
        if (wp_nav.reached_wp_destination()) {
            advance_to_next_survey_waypoint();
        }

        // Monitor survey progress
        monitor_survey_progress();
    }

private:
    size_t current_survey_waypoint;
    uint32_t survey_start_time;

    void generate_survey_line(const SurveyParameters &params, 
                            float line_offset, 
                            bool reverse)
    {
        // Calculate line endpoints
        Location line_start = params.survey_area_center;
        Location line_end = params.survey_area_center;
        
        // Offset to line position
        line_start.offset(-params.area_length_m/2, line_offset);
        line_end.offset(params.area_length_m/2, line_offset);
        
        // Set altitude
        Location::AltFrame alt_frame = params.use_terrain_following ? 
            Location::AltFrame::ABOVE_TERRAIN : Location::AltFrame::ABOVE_ORIGIN;
            
        line_start.set_alt_cm(params.survey_altitude_m * 100, alt_frame);
        line_end.set_alt_cm(params.survey_altitude_m * 100, alt_frame);
        
        // Add waypoints
        if (reverse) {
            survey_waypoints.push_back(line_end);
            survey_waypoints.push_back(line_start);
        } else {
            survey_waypoints.push_back(line_start);
            survey_waypoints.push_back(line_end);
        }
    }

    void configure_for_survey()
    {
        // Configure navigation for survey accuracy
        wp_nav.set_speed_NE_cms(800);      // 8 m/s - balance speed and quality
        wp_nav.set_speed_up_cms(300);      // 3 m/s climb
        wp_nav.set_speed_down_cms(200);    // 2 m/s descent

        // Tighter waypoint radius for survey accuracy
        // wp_nav._wp_radius_cm.set(200);        // 2m radius

        gcs().send_text(MAV_SEVERITY_INFO, "Navigation configured for survey");
    }

    bool navigate_to_current_survey_waypoint()
    {
        if (current_survey_waypoint >= survey_waypoints.size()) {
            gcs().send_text(MAV_SEVERITY_INFO, "Survey mission complete");
            return false;
        }

        Location current_wp = survey_waypoints[current_survey_waypoint];

        // Set destination with next waypoint optimization if available
        if (current_survey_waypoint + 1 < survey_waypoints.size()) {
            Location next_wp = survey_waypoints[current_survey_waypoint + 1];
            
            if (!wp_nav.set_wp_destination_loc(current_wp)) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set survey waypoint");
                return false;
            }
            
            wp_nav.set_wp_destination_next_loc(next_wp);
        } else {
            if (!wp_nav.set_wp_destination_loc(current_wp)) {
                return false;
            }
        }

        gcs().send_text(MAV_SEVERITY_INFO, "Survey waypoint %u/%u", 
                       (unsigned)(current_survey_waypoint + 1), 
                       (unsigned)survey_waypoints.size());
        return true;
    }

    void advance_to_next_survey_waypoint()
    {
        current_survey_waypoint++;
        
        if (current_survey_waypoint >= survey_waypoints.size()) {
            complete_survey();
        } else {
            navigate_to_current_survey_waypoint();
        }
    }

    void monitor_survey_progress()
    {
        static uint32_t last_progress_report = 0;
        uint32_t now = AP_HAL::millis();
        
        if (now - last_progress_report > 10000) {  // Every 10 seconds
            float progress = (float)current_survey_waypoint / survey_waypoints.size() * 100.0f;
            float elapsed_min = (now - survey_start_time) / 60000.0f;
            
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Survey progress: %.1f%% (%.1f min elapsed)", 
                           progress, elapsed_min);
            
            last_progress_report = now;
        }
    }

    void complete_survey()
    {
        uint32_t total_time_ms = AP_HAL::millis() - survey_start_time;
        float total_time_min = total_time_ms / 60000.0f;
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Survey complete: %u waypoints in %.1f minutes", 
                       (unsigned)survey_waypoints.size(), total_time_min);
    }

public:
    // Survey status accessors
    bool is_survey_active() const { 
        return current_survey_waypoint < survey_waypoints.size(); 
    }
    
    float get_survey_progress() const {
        if (survey_waypoints.empty()) return 0.0f;
        return (float)current_survey_waypoint / survey_waypoints.size() * 100.0f;
    }
    
    size_t get_total_waypoints() const { 
        return survey_waypoints.size(); 
    }
};
```

This comprehensive Examples.md file provides practical usage examples for all major components of the AC_WPNav library, including detailed code samples, integration patterns, and troubleshooting guidance. The examples demonstrate real-world usage scenarios while maintaining focus on safety-critical autonomous vehicle operations.

The document is structured to serve both as a learning resource for new developers and as a reference guide for experienced users implementing complex navigation features in ArduPilot-based systems.