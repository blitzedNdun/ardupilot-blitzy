# AP_Mission Class API Reference

## Overview

The AP_Mission class is ArduPilot's core mission management system responsible for handling MAVLink command missions. It manages a list of commands made up of "navigation", "do", and "conditional" commands, providing persistent storage, execution control, and state management for autonomous vehicle operations.

**Source Files:**
- `libraries/AP_Mission/AP_Mission.h` - Class interface and structure definitions
- `libraries/AP_Mission/AP_Mission.cpp` - Core implementation and command processing
- `libraries/AP_Mission/AP_Mission_config.h` - Compile-time configuration options

**Key Features:**
- Persistent mission storage in EEPROM with version management
- Support for complex mission logic including conditional commands and jumps
- Thread-safe access with semaphore protection
- MAVLink protocol integration for ground control station communication
- Comprehensive failsafe and error handling mechanisms
- Support for mission resume with position rewind capabilities

## Mission Architecture

```mermaid
stateDiagram-v2
    [*] --> MISSION_STOPPED
    MISSION_STOPPED --> MISSION_RUNNING: start() or resume()
    MISSION_RUNNING --> MISSION_COMPLETE: Mission completed
    MISSION_RUNNING --> MISSION_STOPPED: stop()
    MISSION_COMPLETE --> MISSION_RUNNING: start()
    MISSION_COMPLETE --> [*]: clear()
    MISSION_STOPPED --> [*]: clear()
```

## Class Declaration

```cpp
class AP_Mission
{
public:
    // Mission state enumeration
    enum mission_state {
        MISSION_STOPPED=0,
        MISSION_RUNNING=1,
        MISSION_COMPLETE=2
    };

    // Constructor with callback functions
    AP_Mission(mission_cmd_fn_t cmd_start_fn, 
               mission_cmd_fn_t cmd_verify_fn, 
               mission_complete_fn_t mission_complete_fn);
    
    // Public API methods...
};
```

## Core Data Structures

### Mission_Command Structure

The fundamental unit of mission storage containing command information and parameters.

```cpp
struct Mission_Command {
    uint16_t index;             // Command position in mission list
    uint16_t id;                // MAVLink command ID
    uint16_t p1;                // General purpose parameter 1
    Content content;            // Command-specific data union
    uint8_t type_specific_bits; // Additional storage bits for special cases
    
    // Utility methods
    const char *type() const;
    bool operator ==(const Mission_Command &b) const;
    bool operator !=(const Mission_Command &b) const;
    float get_loiter_turns(void) const;
};
```

**Important Notes:**
- `index` field is automatically managed by the mission system
- `id` field corresponds to MAVLink command IDs (MAV_CMD_*)
- `content` union varies based on command type (location, jump parameters, etc.)
- Commands are stored in packed binary format for EEPROM efficiency

## Public Method Reference

### Initialization and Lifecycle Management

#### init()
```cpp
/**
 * @brief Initialize the mission system and validate storage
 * 
 * @details Performs comprehensive mission system initialization including:
 *          - EEPROM version validation and migration if needed
 *          - Jump tracking table initialization
 *          - Mission clearing if CLEAR_ON_BOOT option is set
 *          - SD card storage setup if available
 * 
 * @note Must be called once during vehicle startup before any other mission operations
 * @warning Will clear existing mission if version mismatch detected
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:64
 */
void init();
```

#### start()
```cpp
/**
 * @brief Start mission execution from the beginning
 * 
 * @details Resets the mission to the first command and begins execution.
 *          Sets mission state to MISSION_RUNNING and advances to the first
 *          navigation command. All jump tracking is reset.
 * 
 * @note Automatically calls reset() to clear any previous mission state
 * @warning Will complete mission immediately if no valid commands found
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:109
 */
void start();
```

#### stop()
```cpp
/**
 * @brief Stop mission execution
 * 
 * @details Sets mission state to MISSION_STOPPED. Subsequent calls to update()
 *          will have no effect until mission is started or resumed.
 *          Current command execution is preserved for potential resume.
 * 
 * @note Does not reset mission progress - use resume() to continue
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:123
 */
void stop();
```

#### resume()
```cpp
/**
 * @brief Resume mission execution from last position
 * 
 * @details Continues mission execution from where it was previously stopped.
 *          Handles resume position rewinding if MIS_REPEAT_DIST is configured.
 *          Validates cached commands against current storage for consistency.
 * 
 * @note If mission was MISSION_COMPLETE, calls start() instead
 * @note Reactivates current navigation and do commands
 * @warning Will start from beginning if cached command is invalid
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:130
 */
void resume();
```

#### start_or_resume()
```cpp
/**
 * @brief Start or resume mission based on MIS_RESTART parameter
 * 
 * @details Automatically chooses between start() and resume() based on
 *          the MIS_RESTART parameter setting and _force_resume flag.
 * 
 * @note MIS_RESTART=0: Resume from last position
 * @note MIS_RESTART=1: Restart from beginning
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:248
 */
void start_or_resume();
```

### Mission State Queries

#### state()
```cpp
/**
 * @brief Get current mission execution state
 * 
 * @return mission_state Current state (MISSION_STOPPED, MISSION_RUNNING, or MISSION_COMPLETE)
 * 
 * @note Thread-safe, no side effects
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:493
 */
mission_state state() const;
```

#### num_commands()
```cpp
/**
 * @brief Get total number of commands in mission
 * 
 * @return uint16_t Total command count including home position at index 0
 * 
 * @note Returns 0 if no mission loaded
 * @note Home position is always counted if present
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:500
 */
uint16_t num_commands() const;
```

#### num_commands_max()
```cpp
/**
 * @brief Get maximum number of commands that can be stored
 * 
 * @return uint16_t Maximum command capacity based on available storage
 * 
 * @details Capacity depends on EEPROM size and potential SD card extension.
 *          Calculated during init() based on available storage space.
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:506
 */
uint16_t num_commands_max() const;
```

#### present()
```cpp
/**
 * @brief Check if mission contains actual waypoints
 * 
 * @return bool True if mission has commands beyond home position
 * 
 * @details Returns true only if _cmd_total > 1, indicating mission has
 *          real commands beyond the home position stored at index 0.
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:511
 */
bool present() const;
```

### Mission Management Operations

#### clear()
```cpp
/**
 * @brief Clear all mission commands
 * 
 * @return bool True if successfully cleared, false if mission is running while armed
 * 
 * @details Removes all commands from storage and resets mission state.
 *          Safety check prevents clearing mission while armed and running.
 * 
 * @warning Cannot clear mission while armed and running for safety
 * @note Sets mission state to MISSION_STOPPED
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:278
 */
bool clear();
```

#### reset()
```cpp
/**
 * @brief Reset mission to first command without clearing storage
 * 
 * @details Resets mission execution state to beginning:
 *          - Clears loaded command flags
 *          - Resets command indices to NONE
 *          - Reinitializes jump tracking
 *          - Clears waypoint history
 * 
 * @note Does not affect mission storage, only execution state
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:260
 */
void reset();
```

#### truncate()
```cpp
/**
 * @brief Remove all mission commands beyond specified index
 * 
 * @param[in] index Index after which to remove commands
 * 
 * @details Reduces mission size by removing commands at index and beyond.
 *          Updates _cmd_total parameter and saves to storage.
 * 
 * @note Mission change timestamp is updated
 * @warning Irreversible operation - removed commands cannot be recovered
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:300
 */
void truncate(uint16_t index);
```

#### update()
```cpp
/**
 * @brief Execute mission logic and advance commands
 * 
 * @details Core mission execution method that must be called regularly:
 *          - Verifies and advances navigation commands
 *          - Processes do/conditional commands
 *          - Handles mission completion
 *          - Updates exit position tracking
 * 
 * @note Should be called at 10Hz or higher for proper operation
 * @note Returns immediately if mission not running or no commands
 * @warning Mission completion triggers automatic state change
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:310
 */
void update();
```

### Command Storage and Retrieval

#### add_cmd()
```cpp
/**
 * @brief Add command to end of mission
 * 
 * @param[in,out] cmd Command to add (index field will be updated)
 * @return bool True if successfully added, false on storage failure
 * 
 * @details Appends command to mission list and writes to persistent storage.
 *          Automatically adds home position if this is the first command.
 *          Updates cmd.index with the new position in the mission.
 * 
 * @note Home position is automatically added as command 0 if needed
 * @note Mission total count is incremented and saved
 * @warning Storage failure can occur if EEPROM is full or corrupted
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:499
 */
bool add_cmd(Mission_Command& cmd);
```

#### replace_cmd()
```cpp
/**
 * @brief Replace command at specified index
 * 
 * @param[in] index Position in mission to replace
 * @param[in] cmd New command data
 * @return bool True if successfully replaced, false on failure
 * 
 * @details Overwrites existing command at specified position.
 *          Replacing active command has no effect until command is restarted.
 * 
 * @note Index 0 (home) cannot be replaced and returns true without action
 * @note Does not affect mission execution until command restart
 * @warning Index validation is performed - invalid indices return false
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:522
 */
bool replace_cmd(uint16_t index, const Mission_Command& cmd);
```

#### read_cmd_from_storage()
```cpp
/**
 * @brief Load command from persistent storage
 * 
 * @param[in] index Command index to retrieve
 * @param[out] cmd Command structure to populate
 * @return bool True if successfully loaded, false on failure
 * 
 * @details Reads command from EEPROM storage and converts from packed format.
 *          Special handling for home position (index 0) which is dynamically
 *          generated from AHRS home position.
 * 
 * @note Index 0 returns current home position from AHRS
 * @note Thread-safe with semaphore protection
 * @warning Returns false for invalid indices or storage corruption
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:818
 */
bool read_cmd_from_storage(uint16_t index, Mission_Command& cmd) const;
```

#### get_item()
```cpp
/**
 * @brief Get mission item in MAVLink format
 * 
 * @param[in] index Command index to retrieve
 * @param[out] result MAVLink mission item structure
 * @return bool True if successfully retrieved, false on failure
 * 
 * @details Retrieves command from storage and converts to MAVLink format
 *          suitable for ground control station communication.
 *          Sets current field if this is the active command.
 * 
 * @note Primarily used for MAVLink mission protocol implementation
 * @note Compatible with Lua scripting interface
 * @warning Index validation prevents out-of-bounds access
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:751
 */
bool get_item(uint16_t index, mavlink_mission_item_int_t& result) const;
```

#### set_item()
```cpp
/**
 * @brief Set mission item from MAVLink format
 * 
 * @param[in] index Position to set (or append if at end)
 * @param[in] source MAVLink mission item data
 * @return bool True if successfully set, false on failure
 * 
 * @details Converts MAVLink format to internal storage format.
 *          Special handling for index at mission end to append new commands.
 *          Prevents modification of home position (index 0).
 * 
 * @note Index == num_commands() appends new command
 * @note Index 0 (home) modification returns true but has no effect
 * @note Used by MAVLink mission upload protocol
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:716
 */
bool set_item(uint16_t index, mavlink_mission_item_int_t& source);
```

### Navigation Command Management

#### get_current_nav_cmd()
```cpp
/**
 * @brief Get currently active navigation command
 * 
 * @return const Mission_Command& Reference to current navigation command
 * 
 * @details Returns the navigation command currently being executed.
 *          Navigation commands control vehicle movement and positioning.
 * 
 * @note May have invalid index (AP_MISSION_CMD_INDEX_NONE) if no command loaded
 * @note Thread-safe for read access
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:561
 */
const Mission_Command& get_current_nav_cmd() const;
```

#### get_current_nav_index()
```cpp
/**
 * @brief Get index of current navigation command
 * 
 * @return uint16_t Current navigation command index (0 if none active)
 * 
 * @details Returns index of active navigation command for MAVLink reporting.
 *          Returns 0 if no command is currently loaded.
 * 
 * @note Used for MAVLink MISSION_CURRENT message
 * @note Returns 0 rather than NONE for protocol compatibility
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:569
 */
uint16_t get_current_nav_index() const;
```

#### get_current_nav_id()
```cpp
/**
 * @brief Get MAVLink ID of current navigation command
 * 
 * @return uint16_t Current navigation command ID (MAV_CMD_*)
 * 
 * @details Returns the MAVLink command identifier for the active
 *          navigation command for logging and telemetry purposes.
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:575
 */
uint16_t get_current_nav_id() const;
```

#### get_next_nav_cmd()
```cpp
/**
 * @brief Find next navigation command starting from specified index
 * 
 * @param[in] start_index Index to begin search from
 * @param[out] cmd Command structure to populate with found command
 * @return bool True if navigation command found, false if reached end
 * 
 * @details Searches mission from start_index for next navigation command.
 *          Accounts for DO_JUMP commands but does not increment jump counters.
 *          Skips conditional and do commands in search.
 * 
 * @note Does not modify jump tracking counters
 * @note Used for mission preview and planning
 * @warning Does not validate mission logic or detect infinite loops
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:552
 */
bool get_next_nav_cmd(uint16_t start_index, Mission_Command& cmd);
```

#### set_current_cmd()
```cpp
/**
 * @brief Jump to specified command index
 * 
 * @param[in] index Mission index to jump to
 * @return bool True if successfully set, false on failure
 * 
 * @details Changes mission execution to specified command index.
 *          Handles mission state transitions and command initialization.
 *          Clears waypoint history and resets landing/return path flags.
 * 
 * @note Resets waypoint tracking history
 * @note Special handling for index 0 (restart mission)
 * @warning Mission must be in valid state for operation
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:597
 */
bool set_current_cmd(uint16_t index);
```

#### restart_current_nav_cmd()
```cpp
/**
 * @brief Restart current navigation command
 * 
 * @return bool True if successfully restarted, false on failure
 * 
 * @details Reinitializes the currently active navigation command.
 *          Used to handle external changes to mission or vehicle state.
 *          Only operates if mission is currently running.
 * 
 * @note Mission must be in MISSION_RUNNING state
 * @note Validates current command index before restart
 * @warning Returns false if mission stopped or invalid command
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:699
 */
bool restart_current_nav_cmd();
```

### Mission Navigation Utilities

#### get_next_ground_course_cd()
```cpp
/**
 * @brief Calculate ground course to next navigation waypoint
 * 
 * @param[in] default_angle Default angle to return if calculation fails
 * @return int32_t Ground course in centidegrees (0-36000)
 * 
 * @details Calculates bearing from current navigation command to the next
 *          navigation command with a location. Special handling for commands
 *          without location coordinates.
 * 
 * @note Returns default_angle for non-location commands
 * @note Useful for flight path planning and turn anticipation
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:574
 */
int32_t get_next_ground_course_cd(int32_t default_angle);
```

#### starts_with_takeoff_cmd()
```cpp
/**
 * @brief Check if mission begins with takeoff command
 * 
 * @return bool True if mission starts with takeoff, false otherwise
 * 
 * @details Analyzes mission to determine if first navigation command
 *          is a takeoff command. Considers MIS_RESTART setting and
 *          current mission position. Skips non-navigation commands.
 * 
 * @note Considers NAV_TAKEOFF, NAV_VTOL_TAKEOFF, NAV_TAKEOFF_LOCAL
 * @note Skips delay and auxiliary function commands
 * @note Used for pre-flight validation and safety checks
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:222
 */
bool starts_with_takeoff_cmd();
```

### Historical Navigation Data

#### get_prev_nav_cmd_id()
```cpp
/**
 * @brief Get previous navigation command ID
 * 
 * @return uint16_t Previous navigation command ID or AP_MISSION_CMD_ID_NONE
 * 
 * @details Returns MAVLink command ID of the previously executed navigation
 *          command. Used for mission logic that depends on previous waypoint.
 *          Returns NONE if no previous command exists.
 * 
 * @note Memory efficient - stores only ID, not full command
 * @note Updated automatically during mission execution
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:583
 */
uint16_t get_prev_nav_cmd_id() const;
```

#### get_prev_nav_cmd_index()
```cpp
/**
 * @brief Get previous navigation command index
 * 
 * @return uint16_t Previous navigation command index or AP_MISSION_CMD_INDEX_NONE
 * 
 * @details Returns mission index of previously executed navigation command.
 *          Useful for mission backtracking and progress reporting.
 * 
 * @note Returns NONE constant if no previous command
 * @note Automatically maintained during mission progression
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:591
 */
uint16_t get_prev_nav_cmd_index() const;
```

#### get_prev_nav_cmd_with_wp_index()
```cpp
/**
 * @brief Get previous navigation command with waypoint
 * 
 * @return uint16_t Index of previous waypoint command or AP_MISSION_CMD_INDEX_NONE
 * 
 * @details Returns index of most recent navigation command that contained
 *          a location/waypoint. Excludes navigation commands without coordinates.
 *          Used for resume operations and position tracking.
 * 
 * @note Only tracks commands with actual geographic coordinates
 * @note Critical for mission resume functionality
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:599
 */
uint16_t get_prev_nav_cmd_with_wp_index() const;
```

### Do Command Management

#### get_current_do_cmd()
```cpp
/**
 * @brief Get currently active do/conditional command
 * 
 * @return const Mission_Command& Reference to current do command
 * 
 * @details Returns the do or conditional command currently being processed.
 *          Do commands execute actions or set conditions during navigation.
 * 
 * @note May have invalid index if no do command is active
 * @note Do commands can run concurrently with navigation commands
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:615
 */
const Mission_Command& get_current_do_cmd() const;
```

#### get_current_do_cmd_id()
```cpp
/**
 * @brief Get MAVLink ID of current do command
 * 
 * @return uint16_t Current do command ID (MAV_CMD_DO_*)
 * 
 * @details Returns MAVLink command identifier for currently active
 *          do/conditional command for telemetry and logging.
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:621
 */
uint16_t get_current_do_cmd_id() const;
```

### Mission Analysis and Validation

#### is_nav_cmd()
```cpp
/**
 * @brief Determine if command is a navigation command
 * 
 * @param[in] cmd Command to analyze
 * @return bool True if navigation command, false if do/conditional
 * 
 * @details Static method to classify command types. Navigation commands
 *          control vehicle movement while do/conditional commands perform
 *          actions or evaluate conditions.
 * 
 * @note Static method - can be called without instance
 * @note Based on MAVLink command ID ranges and special cases
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:540
 */
static bool is_nav_cmd(const Mission_Command& cmd);
```

#### contains_item()
```cpp
/**
 * @brief Check if mission contains specific command type
 * 
 * @param[in] command MAVLink command ID to search for
 * @return bool True if command type found in mission, false otherwise
 * 
 * @details Searches entire mission for specified command type.
 *          Useful for capability checking and mission validation.
 * 
 * @note Searches all commands including home position
 * @note Thread-safe with semaphore protection
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:718
 */
bool contains_item(MAV_CMD command) const;
```

#### contains_terrain_alt_items()
```cpp
/**
 * @brief Check if mission uses terrain-relative altitudes
 * 
 * @return bool True if terrain altitude commands present, false otherwise
 * 
 * @details Analyzes mission for commands using terrain-relative altitude.
 *          Result is cached for performance and updated when mission changes.
 *          Critical for terrain database requirements.
 * 
 * @note Result is memoized for performance
 * @note Updated automatically when mission changes
 * @warning Terrain relative missions require terrain database
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:721
 */
bool contains_terrain_alt_items(void);
```

#### cmd_has_location()
```cpp
/**
 * @brief Check if command type includes location data
 * 
 * @param[in] command MAVLink command ID to check
 * @return bool True if command stores location, false otherwise
 * 
 * @details Static method to determine if command type includes geographic
 *          coordinates. Used for storage optimization and data processing.
 * 
 * @note Static method - no instance required
 * @note Critical for proper storage format selection
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:724
 */
static bool cmd_has_location(const uint16_t command);
```

### Advanced Mission Operations

#### get_landing_sequence_start()
```cpp
/**
 * @brief Find nearest landing sequence start point
 * 
 * @param[in] current_loc Current vehicle position
 * @return uint16_t Index of nearest DO_LAND_START or 0 if none found
 * 
 * @details Searches mission for DO_LAND_START commands and returns
 *          the index of the nearest one based on current position.
 *          Used for emergency landing procedures.
 * 
 * @note Returns 0 if no suitable landing sequence found
 * @note Distance calculation includes waypoint path estimation
 * @warning Emergency use only - bypasses normal mission logic
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:663
 */
uint16_t get_landing_sequence_start(const Location &current_loc);
```

#### jump_to_landing_sequence()
```cpp
/**
 * @brief Jump to nearest landing sequence
 * 
 * @param[in] current_loc Current vehicle position
 * @return bool True if successfully jumped to landing, false if none available
 * 
 * @details Finds and jumps to nearest DO_LAND_START command.
 *          Sets mission index and activates landing sequence flag.
 *          Used for failsafe landing procedures.
 * 
 * @note Sets in_landing_sequence flag when successful
 * @note Bypasses normal mission progression
 * @warning Emergency procedure - use with caution
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:668
 */
bool jump_to_landing_sequence(const Location &current_loc);
```

#### jump_to_abort_landing_sequence()
```cpp
/**
 * @brief Jump to abort landing sequence
 * 
 * @param[in] current_loc Current vehicle position
 * @return bool True if abort sequence found and activated, false otherwise
 * 
 * @details Searches for and activates abort landing sequence closest to
 *          current position. Used when primary landing must be aborted.
 * 
 * @note Specialized landing abort procedure
 * @note Different from normal landing sequence
 * @warning Emergency abort procedure
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:671
 */
bool jump_to_abort_landing_sequence(const Location &current_loc);
```

### Jump Tags and Branching

#### get_last_jump_tag()
```cpp
/**
 * @brief Get most recent jump tag and its age
 * 
 * @param[out] tag Tag number of last executed jump tag
 * @param[out] age Number of navigation commands since tag execution
 * @return bool True if valid tag data available, false if no tag seen
 * 
 * @details Returns information about the most recently executed JUMP_TAG.
 *          Age increments with each navigation command progression.
 *          Used for conditional mission logic based on tag history.
 * 
 * @note Age=1 means currently executing the tag command
 * @note Age=0 means no tag has been seen
 * @note Only tracks most recent tag
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:762
 */
bool get_last_jump_tag(uint16_t &tag, uint16_t &age) const;
```

#### jump_to_tag()
```cpp
/**
 * @brief Jump to first occurrence of specified jump tag
 * 
 * @param[in] tag Tag number to search for and jump to
 * @return bool True if tag found and jump successful, false otherwise
 * 
 * @details Searches mission for first JUMP_TAG command with matching tag
 *          number and sets mission index to that position.
 *          Used for conditional mission branching.
 * 
 * @note Searches from beginning of mission
 * @note Updates mission index if successful
 * @warning Can create infinite loops if not used carefully
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:766
 */
bool jump_to_tag(const uint16_t tag);
```

#### get_index_of_jump_tag()
```cpp
/**
 * @brief Find index of first matching jump tag
 * 
 * @param[in] tag Tag number to search for
 * @return uint16_t Index of first matching JUMP_TAG or 0 if not found
 * 
 * @details Searches mission for JUMP_TAG command with specified tag number.
 *          Returns mission index without changing current position.
 *          Used for mission analysis and planning.
 * 
 * @note Returns 0 if tag not found
 * @note Does not modify mission state
 * @note Useful for mission validation
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:770
 */
uint16_t get_index_of_jump_tag(const uint16_t tag) const;
```

### Mission State Flags and Options

#### get_in_landing_sequence_flag()
```cpp
/**
 * @brief Check if mission is in landing sequence
 * 
 * @return bool True if currently in landing sequence, false otherwise
 * 
 * @details Returns flag indicating whether mission is currently executing
 *          a landing sequence (after DO_LAND_START or landing command).
 *          Used for flight mode logic and safety systems.
 * 
 * @note Set automatically when landing commands are executed
 * @note Cleared on takeoff commands
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:692
 */
bool get_in_landing_sequence_flag() const;
```

#### get_in_return_path_flag()
```cpp
/**
 * @brief Check if mission is in return path sequence
 * 
 * @return bool True if in return path, false otherwise
 * 
 * @details Returns flag indicating whether mission has passed a
 *          DO_RETURN_PATH_START waypoint or called jump_to_closest_mission_leg().
 *          Used for mission logic that differs during return.
 * 
 * @note Set by DO_RETURN_PATH_START command
 * @note Cleared on takeoff commands
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:697
 */
bool get_in_return_path_flag() const;
```

#### is_resume()
```cpp
/**
 * @brief Check if mission is configured to resume
 * 
 * @return bool True if mission will resume, false if restart
 * 
 * @details Determines resume behavior based on MIS_RESTART parameter
 *          and _force_resume flag. Used by start_or_resume() logic.
 * 
 * @note Based on MIS_RESTART parameter setting
 * @note Can be overridden by _force_resume flag
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:708
 */
bool is_resume() const;
```

#### continue_after_land()
```cpp
/**
 * @brief Check if mission continues after landing
 * 
 * @return bool True if CONTINUE_AFTER_LAND option is set, false otherwise
 * 
 * @details Returns state of MIS_OPTIONS CONTINUE_AFTER_LAND bit.
 *          When true, mission continues after landing if next command is takeoff.
 *          When false, vehicle disarms after landing.
 * 
 * @note Controlled by MIS_OPTIONS parameter bit 2
 * @note Requires next command to be takeoff for continuation
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:746
 */
bool continue_after_land(void) const;
```

### Thread Safety and Synchronization

#### get_semaphore()
```cpp
/**
 * @brief Get reference to mission semaphore for external locking
 * 
 * @return HAL_Semaphore& Reference to mission synchronization semaphore
 * 
 * @details Provides access to internal semaphore for external callers
 *          working with multiple waypoints. Enables atomic operations
 *          across multiple mission method calls.
 * 
 * @note Used for multi-waypoint operations requiring consistency
 * @note Caller responsible for proper lock/unlock semantics
 * @warning Must be used with care to avoid deadlocks
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:712
 */
HAL_Semaphore &get_semaphore(void);
```

### MAVLink Protocol Integration

#### mavlink_int_to_mission_cmd()
```cpp
/**
 * @brief Convert MAVLink mission item to internal command format
 * 
 * @param[in] packet MAVLink mission item (MISSION_ITEM_INT format)
 * @param[out] cmd Internal Mission_Command structure to populate
 * @return MAV_MISSION_RESULT Result code (MAV_MISSION_ACCEPTED on success)
 * 
 * @details Static method to convert MAVLink MISSION_ITEM_INT messages
 *          to internal Mission_Command format. Performs validation
 *          and parameter sanity checking during conversion.
 * 
 * @note Static method - no instance required
 * @note Validates all parameters for safety
 * @warning Returns error codes for invalid parameters
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:648
 */
static MAV_MISSION_RESULT mavlink_int_to_mission_cmd(const mavlink_mission_item_int_t& packet, 
                                                     AP_Mission::Mission_Command& cmd);
```

#### mission_cmd_to_mavlink_int()
```cpp
/**
 * @brief Convert internal command to MAVLink mission item format
 * 
 * @param[in] cmd Internal Mission_Command structure
 * @param[out] packet MAVLink mission item to populate
 * @return bool True if conversion successful, false on failure
 * 
 * @details Static method to convert internal Mission_Command format
 *          to MAVLink MISSION_ITEM_INT message for ground station communication.
 *          Handles all supported command types and parameters.
 * 
 * @note Static method - no instance required
 * @note Used for mission download to ground control stations
 * @note Ensures MAVLink protocol compliance
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:652
 */
static bool mission_cmd_to_mavlink_int(const AP_Mission::Mission_Command& cmd, 
                                       mavlink_mission_item_int_t& packet);
```

### Utility and Maintenance Methods

#### write_home_to_storage()
```cpp
/**
 * @brief Write home position to mission storage
 * 
 * @details Writes the special purpose command 0 (home position) to storage.
 *          Home position is taken directly from AHRS home location.
 *          Called automatically when mission is first created.
 * 
 * @note Home position is always stored at index 0
 * @note Home position is dynamically updated from AHRS
 * @note Required for proper mission operation
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:639
 */
void write_home_to_storage();
```

#### last_change_time_ms()
```cpp
/**
 * @brief Get timestamp of last mission modification
 * 
 * @return uint32_t Millisecond timestamp of last mission change
 * 
 * @details Returns system time when mission was last modified.
 *          Used for cache invalidation and change detection.
 *          Updated automatically when mission commands are modified.
 * 
 * @note Timestamp in AP_HAL::millis() format
 * @note Updated on any structural mission change
 * @note Used for mission synchronization
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:655
 */
uint32_t last_change_time_ms(void) const;
```

#### reset_wp_history()
```cpp
/**
 * @brief Reset waypoint history tracking
 * 
 * @details Clears the waypoint history array used for mission resume
 *          and position tracking. Called when mission index is manually set
 *          or mission is restarted to prevent invalid history data.
 * 
 * @note Prevents recalling previous mission history on restart
 * @note Called automatically by set_current_cmd()
 * @note Required for proper resume operation
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:727
 */
void reset_wp_history(void);
```

#### is_valid_index()
```cpp
/**
 * @brief Validate mission index range
 * 
 * @param[in] index Mission index to validate
 * @return bool True if index is within valid range, false otherwise
 * 
 * @details Checks if provided index is within current mission bounds.
 *          Used for bounds checking before mission operations.
 * 
 * @note Valid range is 0 to _cmd_total-1
 * @note Does not validate command content, only index range
 * 
 * Source: libraries/AP_Mission/AP_Mission.h:772
 */
bool is_valid_index(const uint16_t index) const;
```

## Configuration Parameters

### MIS_TOTAL
```cpp
/**
 * @brief Total mission commands parameter
 * 
 * @details Read-only parameter containing the total number of mission
 *          commands loaded by the ground station. Updated automatically
 *          when mission is modified. Used for mission validation.
 * 
 * @param Range: 0-32766
 * @param User: Advanced (Read-only)
 * @param Flag: Internal use only
 * 
 * @warning Do not modify manually - managed automatically by mission system
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:31
 */
AP_Int16 _cmd_total;
```

### MIS_RESTART
```cpp
/**
 * @brief Mission restart behavior parameter
 * 
 * @details Controls mission starting point when entering Auto mode.
 *          Determines whether to restart from beginning or resume from
 *          last executed command.
 * 
 * @param Values: 0=Resume Mission, 1=Restart Mission
 * @param Default: 0 (Resume)
 * @param User: Advanced
 * 
 * @note Can be overridden by _force_resume flag
 * @note Critical for mission continuation after mode changes
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:38
 */
AP_Int8 _restart;
```

### MIS_OPTIONS
```cpp
/**
 * @brief Mission options bitmask parameter
 * 
 * @details Bitmask controlling various mission behaviors and options.
 *          Each bit enables specific mission functionality.
 * 
 * @param Bit 0: Clear Mission on reboot
 * @param Bit 1: Use distance to land calc on battery failsafe
 * @param Bit 2: Continue after land (if next command is takeoff)
 * @param Bit 3: Don't zero jump counter on completion
 * @param Default: 0 (All options disabled)
 * @param User: Advanced
 * 
 * @note Vehicle-specific bit availability varies
 * @note Critical for mission behavior customization
 * 
 * Source: libraries/AP_Mission/AP_Mission.cpp:47
 */
AP_Int16 _options;
```

## Safety Considerations

### Thread Safety
- All public methods are thread-safe through semaphore protection
- Multi-waypoint operations should use `get_semaphore()` for atomic access
- Storage operations are protected against concurrent access

### Mission Validation
- Commands undergo validation during MAVLink conversion
- Parameter ranges are checked for safety compliance
- Mission logic prevents infinite loops in jump commands
- Storage integrity is verified with version checking

### Failsafe Integration
- Mission system integrates with vehicle failsafe mechanisms
- Landing sequences can be activated during emergencies
- Mission continues after power loss through persistent storage
- Safety checks prevent mission clearing while armed and running

### Memory Management
- Fixed memory allocation prevents heap fragmentation
- EEPROM wear leveling extends storage lifetime
- Semaphore protection prevents race conditions
- Cache coherence maintained across mission changes

## Error Handling

### Storage Errors
- EEPROM corruption detection and recovery
- Version mismatch handling with mission clearing
- Storage capacity overflow protection
- Automatic fallback to default behavior

### Command Execution Errors
- Invalid command parameter handling
- Mission completion on execution failure
- Automatic command verification and retry
- Comprehensive error logging and reporting

### State Consistency
- Mission state validation on resume operations
- Command cache coherence checking
- Jump tracking overflow protection
- History buffer management

## Usage Examples

### Basic Mission Operations
```cpp
// Initialize mission system
mission.init();

// Start mission from beginning
mission.start();

// Check if mission is running
if (mission.state() == AP_Mission::MISSION_RUNNING) {
    // Update mission execution (call at 10Hz+)
    mission.update();
}

// Stop mission execution
mission.stop();

// Resume from last position
mission.resume();
```

### Mission Command Management
```cpp
// Add new waypoint command
AP_Mission::Mission_Command cmd = {};
cmd.id = MAV_CMD_NAV_WAYPOINT;
cmd.content.location = target_location;
if (mission.add_cmd(cmd)) {
    // Command added successfully
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Added waypoint %u", cmd.index);
}

// Get current navigation command
const AP_Mission::Mission_Command& nav_cmd = mission.get_current_nav_cmd();
if (nav_cmd.index != AP_MISSION_CMD_INDEX_NONE) {
    // Process current command
    process_navigation_command(nav_cmd);
}
```

### Mission State Queries
```cpp
// Check mission capabilities
if (mission.present()) {
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission loaded: %u commands", 
                  mission.num_commands());
}

// Validate mission requirements
if (mission.contains_terrain_alt_items()) {
    if (!terrain_database_available()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                      "Mission requires terrain database");
    }
}

// Check for takeoff requirement
if (mission.starts_with_takeoff_cmd()) {
    // Ensure vehicle is ready for takeoff
    prepare_for_takeoff();
}
```

### Thread-Safe Multi-Command Operations
```cpp
// Atomic mission modification
{
    WITH_SEMAPHORE(mission.get_semaphore());
    
    // Clear existing mission
    mission.clear();
    
    // Add multiple commands atomically
    for (const auto& waypoint : waypoint_list) {
        AP_Mission::Mission_Command cmd = create_waypoint_command(waypoint);
        mission.add_cmd(cmd);
    }
    
    // Mission is now atomically updated
}
```

## Architecture Integration

The AP_Mission class integrates with several core ArduPilot subsystems:

- **AP_Vehicle**: Mission execution callbacks for vehicle-specific command handling
- **StorageManager**: Persistent mission storage in EEPROM with wear leveling
- **GCS_MAVLink**: Mission upload/download protocol implementation
- **AP_Logger**: Mission command execution logging for analysis
- **AP_AHRS**: Home position management and navigation reference

## Performance Characteristics

- **Update Rate**: Designed for 10Hz+ execution in main flight loop
- **Storage**: Optimized for embedded EEPROM with minimal wear
- **Memory**: Fixed allocation prevents fragmentation in real-time environment
- **Latency**: Microsecond-level command switching for responsive operation

## Version History

- **Version 0x65AE**: Current EEPROM format with enhanced command support
- **Automatic Migration**: Version detection and parameter migration on upgrade
- **Backward Compatibility**: Maintains compatibility with older mission formats

## Related Documentation

- MAVLink Mission Protocol: [MAVLink Common Message Set](https://mavlink.io/en/messages/common.html#mission)
- ArduPilot Mission Planning: [Mission Planning Documentation](https://ardupilot.org/copter/docs/mission-planning-and-analysis.html)
- Storage Manager: `libraries/StorageManager/StorageManager.h`
- Vehicle Integration: `libraries/AP_Vehicle/AP_Vehicle.h`

---

*This API documentation is generated from ArduPilot source code and reflects the current implementation as of the documentation date. For the most current information, refer to the source files listed in each method documentation.*