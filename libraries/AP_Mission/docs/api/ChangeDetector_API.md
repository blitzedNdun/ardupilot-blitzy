# AP_Mission_ChangeDetector API Reference

## Overview

The `AP_Mission_ChangeDetector` class provides efficient change detection for mission commands, specifically designed to support advanced path planning systems including SCurve and spline path generation. This class monitors the next few navigation commands in a mission to detect modifications that require path replanning.

**Primary Use Case**: The change detector is essential for path planning algorithms that need to anticipate upcoming waypoints to generate smooth trajectories. When missions are modified during flight, these systems must detect changes quickly to recompute optimal paths.

## Class Definition

```cpp
class AP_Mission_ChangeDetector
{
public:
    /**
     * @brief Check for changes to mission commands
     * 
     * @details Monitors both mission modification timestamps and current command index
     *          changes to detect when path planning systems need to update their
     *          trajectory calculations. Specifically designed for SCurve and spline
     *          path planning which require advance knowledge of upcoming waypoints.
     * 
     * @return true if mission content has changed since last check, requiring
     *         path replanning; false if no changes detected
     * 
     * @note This method should be called at navigation update rates (typically 10-50Hz)
     *       to ensure timely detection of mission modifications during flight
     * 
     * @warning Returns false if AP_Mission singleton is not available, which may
     *          occur during system initialization or shutdown
     */
    bool check_for_mission_change() WARN_IF_UNUSED;

private:
    /** @brief Maximum number of upcoming commands monitored for changes */
    static const uint8_t mis_change_detect_cmd_max = 3;
    
    /**
     * @brief Change detection state structure
     * 
     * @details Maintains cached copies of mission metadata and upcoming commands
     *          to enable efficient change detection through comparison operations
     */
    struct {
        /** @brief Cached timestamp of last mission modification */
        uint32_t last_change_time_ms;
        
        /** @brief Cached index of current navigation command */
        uint16_t curr_cmd_index;
        
        /** @brief Number of commands stored in cmd array */
        uint8_t cmd_count;
        
        /** @brief Cached copies of upcoming navigation commands */
        AP_Mission::Mission_Command cmd[mis_change_detect_cmd_max];
    } mis_change_detect;
};
```

## Core Algorithm

### Change Detection Logic

The change detector implements a two-phase detection algorithm optimized for performance and accuracy:

#### Phase 1: Lightweight Change Indicators
```cpp
// Check mission modification timestamp
const uint32_t change_time_ms = mission->last_change_time_ms();
const bool update_time_changed = (change_time_ms != mis_change_detect.last_change_time_ms);

// Check current command index progression
const uint16_t curr_cmd_idx = mission->get_current_nav_index();
const bool curr_cmd_idx_changed = (curr_cmd_idx != mis_change_detect.curr_cmd_index);
```

#### Phase 2: Deep Command Content Analysis
When lightweight indicators suggest changes, the algorithm performs detailed command comparison:

```cpp
// Retrieve and compare upcoming navigation commands
uint8_t num_cmds = 0;
uint16_t cmd_idx = curr_cmd_idx;
AP_Mission::Mission_Command cmd[mis_change_detect_cmd_max];

while ((num_cmds < ARRAY_SIZE(cmd)) && mission->get_next_nav_cmd(cmd_idx, cmd[num_cmds])) {
    num_cmds++;
    // Compare with cached command using Mission_Command operator==
    if ((num_cmds > mis_change_detect.cmd_count) || 
        (cmd[num_cmds-1] != mis_change_detect.cmd[num_cmds-1])) {
        cmds_changed = true;
        mis_change_detect.cmd[num_cmds-1] = cmd[num_cmds-1];
    }
    cmd_idx = cmd[num_cmds-1].index + 1;
}
```

### Change Classification

The algorithm distinguishes between two types of changes:

1. **Navigation Progression**: Normal advancement through mission waypoints
   - Current command index changes due to waypoint completion
   - Expected behavior that doesn't require immediate path replanning

2. **Content Modification**: Actual changes to mission command data
   - Mission commands modified during flight
   - New commands added or existing commands deleted
   - Command parameters changed (location, speed, altitude, etc.)

**Return Logic**: The method returns `true` only for content modifications that occur without command index changes, indicating live mission editing that requires path replanning.

## Integration with Path Planning Systems

### SCurve Path Planning Integration

SCurve path planners use smooth acceleration profiles to generate comfortable flight paths through waypoints:

```cpp
// Example integration with SCurve path planning
class SCurvePathPlanner {
    AP_Mission_ChangeDetector change_detector;
    
    void update_path_planning() {
        if (change_detector.check_for_mission_change()) {
            // Mission content changed - recompute SCurve paths
            invalidate_current_path();
            compute_scurve_trajectory();
        }
    }
};
```

**Why Change Detection is Critical**: SCurve algorithms pre-compute velocity and acceleration profiles for multiple upcoming waypoints. Mission changes require immediate recalculation to maintain smooth flight characteristics.

### Spline Path Planning Integration

Spline path planners generate smooth curves through multiple waypoints using polynomial interpolation:

```cpp
// Example spline integration
class SplinePathPlanner {
    AP_Mission_ChangeDetector change_detector;
    
    void update_spline_path() {
        if (change_detector.check_for_mission_change()) {
            // Upcoming waypoints changed - regenerate spline
            clear_spline_cache();
            generate_spline_segments();
        }
    }
};
```

**Performance Consideration**: Spline calculations are computationally intensive. The change detector prevents unnecessary recalculations when missions remain static.

## Usage Examples

### Basic Usage Pattern

```cpp
class NavigationController {
private:
    AP_Mission_ChangeDetector mission_change_detector;
    
public:
    void navigation_update() {
        // Check for mission changes at navigation update rate
        if (mission_change_detector.check_for_mission_change()) {
            handle_mission_change();
        }
        
        // Continue with normal navigation processing
        update_waypoint_navigation();
    }
    
private:
    void handle_mission_change() {
        // Mission content modified during flight
        // Invalidate cached path calculations
        // Trigger path replanning algorithms
        // Log mission modification event
    }
};
```

### Advanced Integration Example

```cpp
class AdvancedPathPlanner {
private:
    AP_Mission_ChangeDetector change_detector;
    bool path_valid = false;
    uint32_t last_plan_time_ms = 0;
    
public:
    void update_path_planning() {
        const uint32_t now = AP_HAL::millis();
        
        // Check for mission changes
        bool mission_changed = change_detector.check_for_mission_change();
        
        // Replan if mission changed or path expired
        if (mission_changed || !path_valid || 
            (now - last_plan_time_ms > PATH_VALIDITY_TIMEOUT_MS)) {
            
            if (mission_changed) {
                // Log mission modification for analysis
                gcs().send_text(MAV_SEVERITY_INFO, "Mission modified - replanning path");
            }
            
            // Execute path planning algorithms
            if (compute_optimal_path()) {
                path_valid = true;
                last_plan_time_ms = now;
            } else {
                // Fallback to basic waypoint navigation
                path_valid = false;
            }
        }
    }
};
```

## Performance Characteristics

### Computational Complexity

| Operation | Time Complexity | Description |
|-----------|----------------|-------------|
| **Timestamp Check** | O(1) | Simple integer comparison |
| **Index Check** | O(1) | Single integer comparison |
| **Command Comparison** | O(k) where k=3 | Fixed number of command comparisons |
| **Mission Command Retrieval** | O(k) | Depends on mission storage implementation |

**Total Algorithm Complexity**: O(1) for no-change cases, O(k) for change detection where k is the fixed monitoring window size (3 commands).

### Memory Usage

| Component | Memory Usage | Notes |
|-----------|-------------|--------|
| **State Structure** | ~200 bytes | Fixed allocation per instance |
| **Cached Commands** | ~150 bytes | 3 × Mission_Command structure size |
| **Metadata** | ~10 bytes | Timestamps and counters |

**Total Memory Footprint**: Approximately 210 bytes per change detector instance.

### Update Rate Recommendations

| System Type | Recommended Rate | Rationale |
|-------------|-----------------|-----------|
| **Basic Navigation** | 10 Hz | Sufficient for waypoint following |
| **SCurve Planning** | 25 Hz | Smooth trajectory updates |
| **Spline Planning** | 50 Hz | High-precision path planning |
| **Competition Flight** | 100 Hz | Maximum responsiveness |

## Thread Safety and Concurrency

### Safety Considerations

The `AP_Mission_ChangeDetector` is **not inherently thread-safe** and requires external synchronization when used in multi-threaded environments:

```cpp
// Example thread-safe usage
class ThreadSafeNavigator {
private:
    AP_Mission_ChangeDetector change_detector;
    HAL_Semaphore navigation_mutex;
    
public:
    void navigation_thread_update() {
        // Acquire lock before accessing change detector
        WITH_SEMAPHORE(navigation_mutex);
        
        if (change_detector.check_for_mission_change()) {
            handle_mission_modification();
        }
    }
};
```

**Critical Section**: The entire `check_for_mission_change()` call should be treated as a critical section to prevent race conditions with mission updates.

### Integration with AP_Mission Synchronization

The underlying `AP_Mission` class provides its own semaphore for thread safety:

```cpp
void synchronized_mission_access() {
    AP_Mission *mission = AP::mission();
    if (mission != nullptr) {
        // Use mission's built-in synchronization
        WITH_SEMAPHORE(mission->get_semaphore());
        
        // Safe to call change detector within this scope
        if (change_detector.check_for_mission_change()) {
            // Handle changes
        }
    }
}
```

## Safety Considerations

### Critical Safety Requirements

1. **Null Pointer Handling**: Always verify `AP::mission()` returns valid pointer
2. **Failsafe Integration**: Change detection must not interfere with emergency procedures
3. **Resource Management**: Ensure change detection doesn't consume excessive CPU time
4. **Timing Constraints**: Maintain real-time performance requirements

### Live Mission Editing Safety

```cpp
void safe_mission_change_handling() {
    if (change_detector.check_for_mission_change()) {
        // Verify vehicle is in safe state for path changes
        if (vehicle_in_critical_phase()) {
            // Log change but defer processing
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "Mission changed during critical phase - deferring update");
            return;
        }
        
        // Safe to process mission changes
        update_navigation_plan();
    }
}

bool vehicle_in_critical_phase() {
    // Check for critical flight phases where mission changes should be deferred
    return (currently_landing() || 
            in_failsafe_mode() || 
            performing_emergency_maneuver());
}
```

### Error Recovery

```cpp
void robust_change_detection() {
    try {
        if (change_detector.check_for_mission_change()) {
            handle_mission_change();
        }
    } catch (...) {
        // Log error and continue with fallback navigation
        gcs().send_text(MAV_SEVERITY_ERROR, 
                      "Mission change detection failed - using fallback navigation");
        
        // Disable advanced path planning
        enable_basic_waypoint_navigation();
    }
}
```

## Limitations and Known Issues

### Current Limitations

1. **Fixed Monitoring Window**: Only monitors next 3 navigation commands
2. **Navigation Commands Only**: Does not detect changes in DO/conditional commands
3. **No Prioritization**: All command changes treated equally regardless of impact
4. **Memory Overhead**: Maintains full command copies rather than checksums

### Future Enhancement Opportunities

```cpp
// Potential enhanced change detector interface
class AP_Mission_ChangeDetector_Enhanced {
public:
    // Configure monitoring window size
    void set_monitoring_window(uint8_t num_commands);
    
    // Get specific change types
    bool location_changed() const;
    bool timing_changed() const;
    bool altitude_changed() const;
    
    // Performance optimization
    bool quick_check_for_changes() const;  // Checksum-based
    bool full_change_analysis();           // Complete comparison
};
```

### Integration Considerations

- **Single Instance**: Designed for single-threaded use per navigation system
- **Mission Dependency**: Requires valid `AP_Mission` singleton instance
- **Storage Overhead**: Each instance maintains independent command cache
- **Update Frequency**: Performance scales with call frequency

## Related Documentation

### Core Dependencies
- [`AP_Mission` API Documentation](./Mission_API.md) - Core mission management
- [`Mission_Command` Structure Reference](./MissionCommand_API.md) - Command data format

### Integration References
- [SCurve Path Planning Guide](../integration/SCurve_Integration.md)
- [Spline Path Planning Guide](../integration/Spline_Integration.md)
- [Advanced Navigation Systems](../guides/Advanced_Navigation.md)

### Performance Analysis
- [Navigation System Performance](../performance/Navigation_Performance.md)
- [Memory Usage Analysis](../performance/Memory_Usage.md)

---

**Source Code Location**: `libraries/AP_Mission/AP_Mission_ChangeDetector.h`, `libraries/AP_Mission/AP_Mission_ChangeDetector.cpp`

**Compilation Requirements**: Requires `AP_MISSION_ENABLED` compile-time flag

**Version**: Compatible with ArduPilot 4.0+ mission system architecture