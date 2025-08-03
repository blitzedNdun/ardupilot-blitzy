# AP_Mission Library Usage Examples

The AP_Mission library is responsible for managing mission commands for autonomous vehicle navigation, including waypoints, DO commands, and conditional commands. This document provides comprehensive usage examples and integration patterns based on the existing test harness and library interface.

## Table of Contents

1. [Basic Integration Setup](#basic-integration-setup)
2. [Mission Initialization](#mission-initialization)
3. [Command Creation Examples](#command-creation-examples)
4. [Callback Implementation Patterns](#callback-implementation-patterns)
5. [Mission Execution and State Management](#mission-execution-and-state-management)
6. [Advanced Mission Scenarios](#advanced-mission-scenarios)
7. [Testing Procedures](#testing-procedures)
8. [Error Handling and Recovery](#error-handling-and-recovery)
9. [Integration Guide for Vehicle-Specific Implementations](#integration-guide-for-vehicle-specific-implementations)

## Basic Integration Setup

### Required Headers and Dependencies

```cpp
#include <AP_HAL/AP_HAL.h>
#include <AP_Mission/AP_Mission.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_AHRS/AP_AHRS.h>
#include <GCS_MAVLink/GCS_Dummy.h>
```

### Basic Class Structure

```cpp
class MissionController {
public:
    void setup();
    void loop();

private:
    // Required subsystems for mission execution
    AP_InertialSensor ins;
    AP_Baro baro;
    AP_GPS gps;
    Compass compass;
    AP_AHRS ahrs{};
    GCS_Dummy _gcs;

    // Mission command execution tracking
    uint8_t nav_cmd_iterations_to_complete = 3;
    uint8_t do_cmd_iterations_to_complete = 1;
    uint8_t nav_cmd_runs = 0;
    uint8_t do_cmd_runs = 0;

    // Callback function declarations
    bool start_cmd(const AP_Mission::Mission_Command& cmd);
    bool verify_cmd(const AP_Mission::Mission_Command& cmd);
    void mission_complete(void);

    // Mission instance with callback bindings
    AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&MissionController::start_cmd, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&MissionController::verify_cmd, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&MissionController::mission_complete, void)
    };
};
```

## Mission Initialization

### Basic Mission Initialization

```cpp
void MissionController::setup() {
    // Initialize HAL and subsystems
    hal.console->printf("AP_Mission library initialization\n");
    
    // Display mission capacity information
    hal.console->printf("Max Num Commands: %d\n", (int)mission.num_commands_max());
    hal.console->printf("Command size: %d bytes\n", (int)AP_MISSION_EEPROM_COMMAND_SIZE);
    
    // Initialize mission storage
    mission.init();
    
    // Clear any existing mission
    mission.clear();
}
```

### Loading Mission from Storage

```cpp
bool load_mission_from_storage() {
    if (mission.num_commands() == 0) {
        hal.console->printf("No mission found in storage\n");
        return false;
    }
    
    hal.console->printf("Loaded mission with %d commands\n", mission.num_commands());
    
    // Validate mission integrity
    AP_Mission::Mission_Command cmd;
    for (uint16_t i = 0; i < mission.num_commands(); i++) {
        if (!mission.read_cmd_from_storage(i, cmd)) {
            hal.console->printf("Failed to read command %d from storage\n", i);
            return false;
        }
    }
    
    return true;
}
```

## Command Creation Examples

### Navigation Commands

#### Waypoint Command

```cpp
void create_waypoint_command(AP_Mission::Mission_Command& cmd, 
                           int32_t lat, int32_t lng, int32_t alt_cm) {
    cmd.id = MAV_CMD_NAV_WAYPOINT;
    cmd.p1 = 0; // Hold time in decimal seconds
    cmd.content.location = Location{
        lat,    // Latitude in 1e7 degrees
        lng,    // Longitude in 1e7 degrees
        alt_cm, // Altitude in centimeters
        Location::AltFrame::ABSOLUTE
    };
    cmd.type_specific_bits = 0;
}

// Example usage
AP_Mission::Mission_Command waypoint_cmd;
create_waypoint_command(waypoint_cmd, 123456780, 234567890, 1000); // 10m altitude
if (!mission.add_cmd(waypoint_cmd)) {
    hal.console->printf("Failed to add waypoint command\n");
}
```

#### Takeoff Command

```cpp
void create_takeoff_command(AP_Mission::Mission_Command& cmd, int32_t alt_cm) {
    cmd.id = MAV_CMD_NAV_TAKEOFF;
    cmd.p1 = 0; // Minimum pitch angle
    cmd.content.location = Location{
        0,      // Latitude (0 = current location)
        0,      // Longitude (0 = current location)
        alt_cm, // Target altitude in centimeters
        Location::AltFrame::ABSOLUTE
    };
    cmd.type_specific_bits = 0;
}
```

#### Return to Launch Command

```cpp
void create_rtl_command(AP_Mission::Mission_Command& cmd) {
    cmd.id = MAV_CMD_NAV_RETURN_TO_LAUNCH;
    cmd.p1 = 0;
    cmd.content.location = Location{
        0, 0, 0, Location::AltFrame::ABSOLUTE
    };
    cmd.type_specific_bits = 0;
}
```

### DO Commands

#### Change Speed Command

```cpp
void create_change_speed_command(AP_Mission::Mission_Command& cmd, 
                               uint8_t speed_type, float target_ms) {
    cmd.id = MAV_CMD_DO_CHANGE_SPEED;
    cmd.p1 = speed_type; // 0=airspeed, 1=ground speed
    cmd.content.speed.speed_type = speed_type;
    cmd.content.speed.target_ms = target_ms;
    cmd.content.speed.throttle_pct = 0; // No throttle change
    cmd.type_specific_bits = 0;
}
```

#### Set ROI (Region of Interest) Command

```cpp
void create_set_roi_command(AP_Mission::Mission_Command& cmd, 
                          int32_t lat, int32_t lng, int32_t alt_cm) {
    cmd.id = MAV_CMD_DO_SET_ROI;
    cmd.p1 = 0;
    cmd.content.location = Location{
        lat, lng, alt_cm, Location::AltFrame::ABSOLUTE
    };
    cmd.type_specific_bits = 0;
}
```

#### Servo Control Command

```cpp
void create_servo_command(AP_Mission::Mission_Command& cmd, 
                        uint8_t channel, uint16_t pwm) {
    cmd.id = MAV_CMD_DO_SET_SERVO;
    cmd.p1 = 0;
    cmd.content.servo.channel = channel;
    cmd.content.servo.pwm = pwm;
    cmd.type_specific_bits = 0;
}
```

### Jump Commands

```cpp
void create_jump_command(AP_Mission::Mission_Command& cmd, 
                       uint16_t target_index, int16_t num_times) {
    cmd.id = MAV_CMD_DO_JUMP;
    cmd.p1 = 0;
    cmd.content.jump.target = target_index;
    cmd.content.jump.num_times = num_times; // -1 for infinite loop
    cmd.type_specific_bits = 0;
}
```

## Callback Implementation Patterns

### Command Start Callback

```cpp
bool MissionController::start_cmd(const AP_Mission::Mission_Command& cmd) {
    // Reset iteration counters based on command type
    if (AP_Mission::is_nav_cmd(cmd)) {
        nav_cmd_runs = 0;
        hal.console->printf("Started NAV cmd #%d id:%d\n", 
                          (int)cmd.index, (int)cmd.id);
        
        // Initialize navigation command specific logic
        switch (cmd.id) {
            case MAV_CMD_NAV_WAYPOINT:
                return start_waypoint_navigation(cmd);
            case MAV_CMD_NAV_TAKEOFF:
                return start_takeoff_sequence(cmd);
            case MAV_CMD_NAV_RETURN_TO_LAUNCH:
                return start_rtl_sequence(cmd);
            default:
                hal.console->printf("Unsupported NAV command: %d\n", cmd.id);
                return false;
        }
    } else {
        do_cmd_runs = 0;
        hal.console->printf("Started DO cmd #%d id:%d\n", 
                          (int)cmd.index, (int)cmd.id);
        
        // Execute DO command immediately
        switch (cmd.id) {
            case MAV_CMD_DO_CHANGE_SPEED:
                return execute_speed_change(cmd);
            case MAV_CMD_DO_SET_ROI:
                return execute_set_roi(cmd);
            case MAV_CMD_DO_SET_SERVO:
                return execute_servo_command(cmd);
            default:
                hal.console->printf("Unsupported DO command: %d\n", cmd.id);
                return false;
        }
    }
}
```

### Command Verification Callback

```cpp
bool MissionController::verify_cmd(const AP_Mission::Mission_Command& cmd) {
    if (AP_Mission::is_nav_cmd(cmd)) {
        nav_cmd_runs++;
        
        // Check command-specific completion criteria
        bool is_complete = false;
        switch (cmd.id) {
            case MAV_CMD_NAV_WAYPOINT:
                is_complete = verify_waypoint_reached(cmd);
                break;
            case MAV_CMD_NAV_TAKEOFF:
                is_complete = verify_takeoff_complete(cmd);
                break;
            case MAV_CMD_NAV_RETURN_TO_LAUNCH:
                is_complete = verify_rtl_complete(cmd);
                break;
            default:
                // Simulate completion after specified iterations
                is_complete = (nav_cmd_runs >= nav_cmd_iterations_to_complete);
                break;
        }
        
        if (!is_complete) {
            hal.console->printf("Verifying NAV cmd #%d iteration:%d\n", 
                              (int)cmd.index, (int)nav_cmd_runs);
            return false;
        } else {
            hal.console->printf("NAV cmd #%d completed!\n", (int)cmd.index);
            return true;
        }
    } else {
        do_cmd_runs++;
        
        // DO commands typically complete immediately or after minimal verification
        if (do_cmd_runs < do_cmd_iterations_to_complete) {
            hal.console->printf("Verifying DO cmd #%d iteration:%d\n", 
                              (int)cmd.index, (int)do_cmd_runs);
            return false;
        } else {
            hal.console->printf("DO cmd #%d completed!\n", (int)cmd.index);
            return true;
        }
    }
}
```

### Mission Complete Callback

```cpp
void MissionController::mission_complete(void) {
    hal.console->printf("\n=== MISSION COMPLETE ===\n");
    
    // Log mission completion statistics
    uint32_t mission_time_ms = AP_HAL::millis() - mission_start_time;
    hal.console->printf("Mission duration: %lu seconds\n", mission_time_ms / 1000);
    hal.console->printf("Total commands executed: %d\n", mission.get_current_nav_index());
    
    // Execute post-mission procedures
    execute_post_mission_actions();
    
    // Optionally restart mission or switch to a different mode
    if (auto_restart_enabled) {
        hal.console->printf("Auto-restarting mission in 5 seconds...\n");
        mission_restart_timer = AP_HAL::millis() + 5000;
    }
}
```

## Mission Execution and State Management

### Starting Mission Execution

```cpp
void start_mission_execution() {
    if (!mission.present()) {
        hal.console->printf("No mission loaded\n");
        return;
    }
    
    // Print mission summary
    print_mission_summary();
    
    // Start mission
    hal.console->printf("Starting mission execution...\n");
    mission_start_time = AP_HAL::millis();
    mission.start();
    
    // Set initial state
    mission_state = MISSION_ACTIVE;
}
```

### Mission State Monitoring

```cpp
void update_mission_state() {
    AP_Mission::mission_state state = mission.state();
    
    switch (state) {
        case AP_Mission::MISSION_STOPPED:
            if (mission_state != MISSION_STOPPED) {
                hal.console->printf("Mission stopped\n");
                mission_state = MISSION_STOPPED;
            }
            break;
            
        case AP_Mission::MISSION_RUNNING:
            if (mission_state != MISSION_ACTIVE) {
                hal.console->printf("Mission running\n");
                mission_state = MISSION_ACTIVE;
            }
            break;
            
        case AP_Mission::MISSION_COMPLETE:
            if (mission_state != MISSION_COMPLETE) {
                hal.console->printf("Mission completed\n");
                mission_state = MISSION_COMPLETE;
            }
            break;
    }
}
```

### Mission Control Operations

```cpp
// Pause mission execution
void pause_mission() {
    if (mission.state() == AP_Mission::MISSION_RUNNING) {
        hal.console->printf("Pausing mission\n");
        mission.stop();
    }
}

// Resume mission execution
void resume_mission() {
    if (mission.state() == AP_Mission::MISSION_STOPPED) {
        hal.console->printf("Resuming mission\n");
        mission.resume();
    }
}

// Jump to specific mission command
bool jump_to_command(uint16_t index) {
    if (index >= mission.num_commands()) {
        hal.console->printf("Invalid command index: %d\n", index);
        return false;
    }
    
    hal.console->printf("Jumping to command %d\n", index);
    return mission.set_current_cmd(index);
}
```

## Advanced Mission Scenarios

### Mission with Jump Commands

```cpp
void create_mission_with_jumps() {
    mission.clear();
    
    // Command #0: Home position
    AP_Mission::Mission_Command home_cmd;
    create_waypoint_command(home_cmd, 123456780, 234567890, 0);
    mission.add_cmd(home_cmd);
    
    // Command #1: Takeoff
    AP_Mission::Mission_Command takeoff_cmd;
    create_takeoff_command(takeoff_cmd, 1000); // 10m
    mission.add_cmd(takeoff_cmd);
    
    // Command #2: First waypoint
    AP_Mission::Mission_Command wp1_cmd;
    create_waypoint_command(wp1_cmd, 123456780, 234567890, 1500);
    mission.add_cmd(wp1_cmd);
    
    // Command #3: Second waypoint
    AP_Mission::Mission_Command wp2_cmd;
    create_waypoint_command(wp2_cmd, 123456790, 234567900, 2000);
    mission.add_cmd(wp2_cmd);
    
    // Command #4: Jump back to waypoint 2, repeat 2 times
    AP_Mission::Mission_Command jump_cmd;
    create_jump_command(jump_cmd, 2, 2);
    mission.add_cmd(jump_cmd);
    
    // Command #5: Return to launch
    AP_Mission::Mission_Command rtl_cmd;
    create_rtl_command(rtl_cmd);
    mission.add_cmd(rtl_cmd);
}
```

### Mission Starting with DO Commands

```cpp
void create_mission_starting_with_do_commands() {
    mission.clear();
    
    // Command #0: Home position
    AP_Mission::Mission_Command home_cmd;
    create_waypoint_command(home_cmd, 123456780, 234567890, 0);
    mission.add_cmd(home_cmd);
    
    // Command #1: First DO command - Set ROI
    AP_Mission::Mission_Command roi_cmd;
    create_set_roi_command(roi_cmd, 123456780, 234567890, 1100);
    mission.add_cmd(roi_cmd);
    
    // Command #2: Second DO command - Change speed
    AP_Mission::Mission_Command speed_cmd;
    create_change_speed_command(speed_cmd, 1, 5.0); // 5 m/s ground speed
    mission.add_cmd(speed_cmd);
    
    // Command #3: First NAV command - Takeoff
    AP_Mission::Mission_Command takeoff_cmd;
    create_takeoff_command(takeoff_cmd, 1000);
    mission.add_cmd(takeoff_cmd);
    
    // Command #4: Third DO command - Servo control
    AP_Mission::Mission_Command servo_cmd;
    create_servo_command(servo_cmd, 9, 1500);
    mission.add_cmd(servo_cmd);
    
    // Command #5: Navigation waypoint
    AP_Mission::Mission_Command wp_cmd;
    create_waypoint_command(wp_cmd, 123456790, 234567890, 1500);
    mission.add_cmd(wp_cmd);
}
```

### Mission Ending with Jump Command

```cpp
void create_mission_ending_with_jump() {
    mission.clear();
    
    // Standard mission setup
    add_home_and_takeoff_commands();
    add_survey_pattern_waypoints();
    
    // Add DO command before final jump
    AP_Mission::Mission_Command final_roi_cmd;
    create_set_roi_command(final_roi_cmd, 123456780, 234567890, 0);
    mission.add_cmd(final_roi_cmd);
    
    // Final jump command that repeats part of the mission
    AP_Mission::Mission_Command final_jump_cmd;
    create_jump_command(final_jump_cmd, 3, 1); // Jump to waypoint 3, once
    mission.add_cmd(final_jump_cmd);
}
```

## Testing Procedures

### Mission Validation Testing

```cpp
bool validate_mission_integrity() {
    if (!mission.present()) {
        hal.console->printf("FAIL: No mission present\n");
        return false;
    }
    
    bool validation_passed = true;
    AP_Mission::Mission_Command cmd;
    
    // Test all commands can be read from storage
    for (uint16_t i = 0; i < mission.num_commands(); i++) {
        if (!mission.read_cmd_from_storage(i, cmd)) {
            hal.console->printf("FAIL: Cannot read command %d\n", i);
            validation_passed = false;
            continue;
        }
        
        // Validate command structure
        if (cmd.index != i) {
            hal.console->printf("FAIL: Command %d has incorrect index %d\n", i, cmd.index);
            validation_passed = false;
        }
        
        // Validate jump command targets
        if (cmd.id == MAV_CMD_DO_JUMP) {
            if (cmd.content.jump.target >= mission.num_commands()) {
                hal.console->printf("FAIL: Jump command %d targets invalid index %d\n", 
                                  i, cmd.content.jump.target);
                validation_passed = false;
            }
        }
    }
    
    if (validation_passed) {
        hal.console->printf("PASS: Mission validation completed successfully\n");
    }
    
    return validation_passed;
}
```

### Resume Test Implementation

```cpp
void run_mission_resume_test() {
    // Create test mission
    create_standard_test_mission();
    
    // Start mission
    mission.start();
    
    // Run for several iterations to get partway through
    for (uint8_t i = 0; i < 7; i++) {
        mission.update();
    }
    
    // Store current state for comparison
    uint16_t pre_stop_nav_index = mission.get_current_nav_index();
    uint16_t pre_stop_nav_id = mission.get_current_nav_id();
    
    // Stop mission
    hal.console->printf("=== STOPPING MISSION ===\n");
    mission.stop();
    
    // Verify mission is stopped
    if (mission.state() != AP_Mission::MISSION_STOPPED) {
        hal.console->printf("FAIL: Mission not in stopped state\n");
        return;
    }
    
    // Update during stopped state (should have no effect)
    for (uint8_t i = 0; i < 5; i++) {
        mission.update();
    }
    
    // Resume mission
    hal.console->printf("=== RESUMING MISSION ===\n");
    mission.resume();
    
    // Verify mission resumed from correct position
    if (mission.get_current_nav_index() != pre_stop_nav_index ||
        mission.get_current_nav_id() != pre_stop_nav_id) {
        hal.console->printf("FAIL: Mission did not resume from correct position\n");
        return;
    }
    
    // Continue mission to completion
    while (mission.state() != AP_Mission::MISSION_COMPLETE) {
        mission.update();
    }
    
    hal.console->printf("PASS: Mission resume test completed successfully\n");
}
```

### Command Replacement Test

```cpp
void run_command_replacement_test() {
    // Create initial mission
    create_standard_test_mission();
    print_mission_summary();
    
    // Start mission and run partway through
    mission.start();
    for (uint8_t i = 0; i < 9; i++) {
        mission.update();
    }
    
    // Replace command #4 with a DO command
    AP_Mission::Mission_Command new_cmd;
    create_set_roi_command(new_cmd, 123456780, 234567890, 1100);
    
    if (!mission.replace_cmd(4, new_cmd)) {
        hal.console->printf("FAIL: Could not replace command 4\n");
        return;
    }
    
    hal.console->printf("PASS: Successfully replaced command #4\n");
    print_mission_summary();
    
    // Continue mission execution to verify replacement worked
    while (mission.state() != AP_Mission::MISSION_COMPLETE) {
        mission.update();
    }
}
```

### Maximum Commands Test

```cpp
void run_maximum_commands_test() {
    mission.clear();
    
    uint16_t commands_added = 0;
    bool failed_to_add = false;
    
    // Add commands until storage is full
    while (!failed_to_add && commands_added < 1000) { // Safety limit
        AP_Mission::Mission_Command cmd;
        create_waypoint_command(cmd, 123456780, 234567890, commands_added * 10);
        
        if (!mission.add_cmd(cmd)) {
            hal.console->printf("Storage full after %d commands\n", commands_added);
            hal.console->printf("Library reports max: %d commands\n", 
                              mission.num_commands_max());
            failed_to_add = true;
        } else {
            commands_added++;
        }
    }
    
    // Verify all commands can be read back
    bool read_test_passed = true;
    for (uint16_t i = 0; i < commands_added; i++) {
        AP_Mission::Mission_Command cmd;
        if (!mission.read_cmd_from_storage(i, cmd)) {
            hal.console->printf("FAIL: Cannot read command %d\n", i);
            read_test_passed = false;
            break;
        }
        
        if (cmd.content.location.alt != i * 10) {
            hal.console->printf("FAIL: Command %d altitude mismatch\n", i);
            read_test_passed = false;
            break;
        }
    }
    
    if (read_test_passed) {
        hal.console->printf("PASS: Successfully wrote and read %d commands\n", 
                          commands_added);
    }
}
```

## Error Handling and Recovery

### Mission Load Error Handling

```cpp
bool load_mission_with_error_handling() {
    if (!mission.present()) {
        hal.console->printf("WARNING: No mission present, creating default mission\n");
        create_default_mission();
        return true;
    }
    
    // Validate mission before execution
    if (!validate_mission_integrity()) {
        hal.console->printf("ERROR: Mission validation failed\n");
        
        // Attempt to clear and reload
        mission.clear();
        if (load_backup_mission()) {
            hal.console->printf("INFO: Loaded backup mission\n");
            return true;
        } else {
            hal.console->printf("ERROR: No valid mission available\n");
            return false;
        }
    }
    
    return true;
}
```

### Command Execution Error Handling

```cpp
bool MissionController::start_cmd(const AP_Mission::Mission_Command& cmd) {
    // Validate command before execution
    if (cmd.id == AP_MISSION_CMD_ID_NONE) {
        hal.console->printf("ERROR: Invalid command ID\n");
        return false;
    }
    
    try {
        if (AP_Mission::is_nav_cmd(cmd)) {
            return start_navigation_command(cmd);
        } else {
            return start_do_command(cmd);
        }
    } catch (...) {
        hal.console->printf("ERROR: Exception in command start for cmd #%d\n", cmd.index);
        
        // Log error for debugging
        log_command_error(cmd, "start_cmd_exception");
        
        // Return false to skip this command
        return false;
    }
}

// Command verification with timeout handling
bool MissionController::verify_cmd(const AP_Mission::Mission_Command& cmd) {
    // Check for command timeout
    uint32_t current_time = AP_HAL::millis();
    if (current_time - cmd_start_time > COMMAND_TIMEOUT_MS) {
        hal.console->printf("WARNING: Command #%d timed out\n", cmd.index);
        
        // Log timeout for analysis
        log_command_error(cmd, "command_timeout");
        
        // Force completion to prevent mission stall
        return true;
    }
    
    // Normal verification logic
    return verify_command_completion(cmd);
}
```

### Recovery Procedures

```cpp
void handle_mission_error(const char* error_type, const AP_Mission::Mission_Command& cmd) {
    hal.console->printf("MISSION ERROR: %s in command #%d (id:%d)\n", 
                      error_type, cmd.index, cmd.id);
    
    // Log error details
    log_mission_error(error_type, cmd);
    
    // Determine recovery action
    switch (get_error_severity(error_type)) {
        case ERROR_SEVERITY_LOW:
            // Continue with next command
            hal.console->printf("INFO: Continuing mission after minor error\n");
            break;
            
        case ERROR_SEVERITY_MEDIUM:
            // Skip problematic command
            hal.console->printf("WARNING: Skipping command due to error\n");
            advance_to_next_command();
            break;
            
        case ERROR_SEVERITY_HIGH:
            // Stop mission and switch to safe mode
            hal.console->printf("ERROR: Stopping mission due to critical error\n");
            mission.stop();
            enter_safe_mode();
            break;
    }
}
```

## Integration Guide for Vehicle-Specific Implementations

### Multirotor Integration Example

```cpp
class CopterMissionController : public MissionController {
private:
    bool start_waypoint_navigation(const AP_Mission::Mission_Command& cmd) override {
        // Set target position for multirotor
        Vector3f target_pos;
        target_pos.x = cmd.content.location.lat * 1e-7f;
        target_pos.y = cmd.content.location.lng * 1e-7f;
        target_pos.z = cmd.content.location.alt * 0.01f;
        
        // Configure position controller
        pos_control.set_target_position(target_pos);
        pos_control.set_max_velocity(wp_nav_speed_ms);
        
        return true;
    }
    
    bool verify_waypoint_reached(const AP_Mission::Mission_Command& cmd) override {
        // Check if multirotor has reached target position within tolerance
        Vector3f current_pos = get_current_position();
        Vector3f target_pos = get_target_position_from_cmd(cmd);
        
        float horizontal_dist = (current_pos - target_pos).length();
        float vertical_dist = fabsf(current_pos.z - target_pos.z);
        
        return (horizontal_dist < WP_RADIUS_M && 
                vertical_dist < WP_RADIUS_VERTICAL_M);
    }
};
```

### Fixed-Wing Integration Example

```cpp
class PlaneMissionController : public MissionController {
private:
    bool start_waypoint_navigation(const AP_Mission::Mission_Command& cmd) override {
        // Set target waypoint for fixed-wing navigation
        Location target_loc = cmd.content.location;
        
        // Configure L1 navigation controller
        nav_controller.set_target_location(target_loc);
        nav_controller.set_desired_speed(cruise_speed_ms);
        
        // Set altitude controller target
        altitude_controller.set_target_altitude(target_loc.alt);
        
        return true;
    }
    
    bool verify_waypoint_reached(const AP_Mission::Mission_Command& cmd) override {
        // Fixed-wing waypoint passing logic
        Location current_loc = get_current_location();
        Location target_loc = cmd.content.location;
        
        // Check if aircraft has passed the waypoint
        return nav_controller.reached_waypoint(current_loc, target_loc);
    }
};
```

### Custom Vehicle Integration Pattern

```cpp
class CustomVehicleMissionController : public MissionController {
public:
    // Vehicle-specific initialization
    void vehicle_specific_init() {
        // Initialize vehicle-specific systems
        init_custom_navigation_system();
        init_custom_actuators();
        
        // Set vehicle-specific mission parameters
        set_vehicle_specific_timeouts();
        configure_vehicle_specific_commands();
    }
    
private:
    // Override base class methods for vehicle-specific behavior
    bool start_cmd(const AP_Mission::Mission_Command& cmd) override {
        // Add vehicle-specific command preprocessing
        if (!preprocess_command_for_vehicle(cmd)) {
            return false;
        }
        
        // Call base implementation
        return MissionController::start_cmd(cmd);
    }
    
    // Vehicle-specific command implementations
    bool execute_custom_command(const AP_Mission::Mission_Command& cmd) {
        switch (cmd.id) {
            case CUSTOM_CMD_DEPLOY_MECHANISM:
                return deploy_custom_mechanism(cmd);
            case CUSTOM_CMD_COLLECT_SAMPLE:
                return collect_sample(cmd);
            default:
                return false;
        }
    }
    
    // Vehicle-specific safety checks
    bool vehicle_safety_check(const AP_Mission::Mission_Command& cmd) {
        // Implement vehicle-specific safety validations
        return check_vehicle_limits(cmd) && 
               check_environmental_conditions(cmd) &&
               check_system_health();
    }
};
```

### Mission Integration Best Practices

1. **Command Validation**: Always validate commands before execution
2. **Error Recovery**: Implement robust error handling for command failures
3. **State Monitoring**: Monitor mission state and vehicle health continuously
4. **Resource Management**: Ensure adequate resources for mission completion
5. **Safety First**: Implement safety checks and emergency procedures
6. **Logging**: Log mission events for analysis and debugging
7. **Testing**: Thoroughly test mission scenarios before deployment

### Example Main Loop Integration

```cpp
void loop() {
    // Update vehicle systems
    update_vehicle_systems();
    
    // Update mission (call at 10Hz or higher)
    mission.update();
    
    // Update mission state monitoring
    update_mission_state();
    
    // Handle any mission errors
    handle_pending_mission_errors();
    
    // Update vehicle navigation based on current mission command
    update_navigation_from_mission();
    
    // Safety monitoring
    monitor_mission_safety();
    
    // Optional: Print mission status periodically
    static uint32_t last_status_print = 0;
    if (AP_HAL::millis() - last_status_print > 5000) {
        print_mission_status();
        last_status_print = AP_HAL::millis();
    }
}
```

This comprehensive usage guide provides practical examples and patterns for integrating the AP_Mission library into various vehicle applications, covering everything from basic setup to advanced mission scenarios and error handling.