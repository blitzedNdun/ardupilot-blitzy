# Mission Item Protocol API Reference

## Overview

The Mission Item Protocol system provides a robust framework for transferring mission items between ArduPilot and Ground Control Stations (GCS) using the MAVLink protocol. This system supports three types of mission items: waypoints, rally points, and geofence items, each with specialized handling through dedicated protocol implementations.

The architecture follows a polymorphic design pattern with an abstract base class `MissionItemProtocol` and concrete implementations for each mission type. This design ensures consistent behavior while allowing type-specific optimizations and validation rules.

## Architecture

### Class Hierarchy

```
MissionItemProtocol (Abstract Base Class)
├── MissionItemProtocol_Waypoints (Mission waypoints)
├── MissionItemProtocol_Rally (Rally points)
└── MissionItemProtocol_Fence (Geofence items)
```

### Core Concepts

**Mission Transfer State Management:**
- Each protocol instance maintains transfer state including receiving status, timeout management, and progress tracking
- Transfer operations are mutually exclusive - only one upload/download can occur per protocol type at a time
- Safety-critical validation ensures mission integrity throughout the transfer process

**Protocol Integration:**
- Seamless integration with AP_Mission, AP_Rally, and AC_Fence subsystems
- Automatic conversion between MAVLink message formats and internal ArduPilot representations
- Comprehensive error handling with detailed result codes and user feedback

---

## MissionItemProtocol Base Class

### Class Declaration

```cpp
/**
 * @brief Abstract base class for mission item transfer protocols
 * 
 * @details MissionItemProtocol objects handle bidirectional transfer of mission
 *          items between ArduPilot and Ground Control Stations. Each concrete
 *          implementation manages a specific type of mission data (waypoints,
 *          rally points, or geofence items).
 * 
 *          The protocol implements a state machine for upload/download operations
 *          with comprehensive timeout handling and error recovery. During active
 *          transfers, the protocol maintains exclusive access to prevent concurrent
 *          modifications that could compromise mission integrity.
 * 
 * @note Thread Safety: Not thread-safe. All methods must be called from the
 *       main scheduler thread.
 * @warning Derived classes must implement all pure virtual methods to ensure
 *          proper protocol operation.
 */
class MissionItemProtocol
```

### Public Interface Methods

#### Mission Request Handling

```cpp
/**
 * @brief Handle mission request list command from GCS
 * 
 * @details Processes MISSION_REQUEST_LIST messages initiating download of stored
 *          mission items to the requesting Ground Control Station. This method
 *          validates the request, checks protocol compatibility, and initiates
 *          the transfer sequence.
 * 
 * @param[in] link      MAVLink connection handling the request
 * @param[in] packet    Parsed MISSION_REQUEST_LIST message data
 * @param[in] msg       Raw MAVLink message for source identification
 * 
 * @pre Protocol must not be currently receiving items
 * @post On success: Transfer state initialized, first item queued for transmission
 * @post On failure: Appropriate MISSION_ACK error sent to requesting GCS
 * 
 * @note Supports both MAVLink v1 and v2 protocols with automatic compatibility detection
 * @warning Rally and Fence protocols require MAVLink v2 for proper operation
 */
void handle_mission_request_list(const class GCS_MAVLINK &link,
                                const mavlink_mission_request_list_t &packet,
                                const mavlink_message_t &msg);

/**
 * @brief Handle mission request with integer coordinates
 * 
 * @details Processes MISSION_REQUEST_INT messages requesting specific mission items
 *          during download operations. Supports high-precision coordinate transfer
 *          using integer latitude/longitude format (1e-7 degrees resolution).
 * 
 * @param[in] link      MAVLink connection handling the request
 * @param[in] packet    Parsed MISSION_REQUEST_INT message with sequence number
 * @param[in] msg       Raw MAVLink message for validation
 * 
 * @return Sends MISSION_ITEM_INT response or MISSION_ACK error
 * 
 * @pre Active download transfer must be in progress
 * @pre Requested sequence number must be valid (0 <= seq < item_count())
 * 
 * @note Preferred over MISSION_REQUEST for improved coordinate precision
 * @warning Invalid sequence numbers trigger transfer abort with error response
 */
void handle_mission_request_int(GCS_MAVLINK &link,
                               const mavlink_mission_request_int_t &packet,
                               const mavlink_message_t &msg);

/**
 * @brief Handle legacy mission request (deprecated)
 * 
 * @details Processes MISSION_REQUEST messages with float coordinates for backward
 *          compatibility. Automatically converts responses to MISSION_ITEM format
 *          but generates warnings encouraging use of MISSION_REQUEST_INT.
 * 
 * @param[in] link      MAVLink connection handling the request
 * @param[in] packet    Parsed MISSION_REQUEST message data
 * @param[in] msg       Raw MAVLink message for validation
 * 
 * @deprecated Use handle_mission_request_int() for improved precision
 * @note Generates one-time warning per transfer about deprecated protocol usage
 */
void handle_mission_request(GCS_MAVLINK &link,
                           const mavlink_mission_request_t &packet,
                           const mavlink_message_t &msg);
```

#### Mission Upload Handling

```cpp
/**
 * @brief Handle mission count message to initiate upload
 * 
 * @details Processes MISSION_COUNT messages starting upload of mission items from
 *          GCS to ArduPilot. Validates count limits, allocates resources, and
 *          initiates the upload state machine.
 * 
 * @param[in] link      MAVLink connection initiating upload
 * @param[in] packet    MISSION_COUNT message with item count
 * @param[in] msg       Raw MAVLink message for source tracking
 * 
 * @pre Protocol must not be currently receiving items
 * @pre Item count must not exceed max_items() limit
 * @post On success: Upload state initialized, first item request sent
 * @post On failure: MISSION_ACK error sent with appropriate result code
 * 
 * @note Allocates temporary storage for mission validation during upload
 * @warning Exceeding maximum item count triggers immediate rejection
 */
void handle_mission_count(class GCS_MAVLINK &link,
                         const mavlink_mission_count_t &packet,
                         const mavlink_message_t &msg);

/**
 * @brief Handle partial mission list update
 * 
 * @details Processes MISSION_WRITE_PARTIAL_LIST messages to update a subset of
 *          stored mission items. Enables efficient mission editing without
 *          complete mission replacement.
 * 
 * @param[in] link      MAVLink connection requesting partial update
 * @param[in] msg       Raw MAVLink message for validation
 * @param[in] packet    Parsed partial list message with index range
 * 
 * @pre Protocol must not be currently receiving items
 * @pre Start/end indices must be valid and within current item count
 * @post Partial upload state initialized for specified range
 * 
 * @note Requires MAVLink v2 for proper operation
 * @warning Overlapping transfers are rejected to prevent data corruption
 */
void handle_mission_write_partial_list(GCS_MAVLINK &link,
                                      const mavlink_message_t &msg,
                                      const mavlink_mission_write_partial_list_t &packet);

/**
 * @brief Handle received mission item
 * 
 * @details Processes MISSION_ITEM_INT messages during upload operations. Validates
 *          item content, sequence numbers, and source authentication before
 *          adding items to the mission storage.
 * 
 * @param[in] msg       Raw MAVLink message for source validation
 * @param[in] cmd       Parsed mission item with integer coordinates
 * 
 * @pre Active upload transfer must be in progress
 * @pre Item sequence number must match expected request_i
 * @pre Message source must match initiating GCS system ID
 * @post On success: Item stored, next item requested or transfer completed
 * @post On failure: Transfer aborted with appropriate error code
 * 
 * @note Automatically converts MISSION_ITEM messages to MISSION_ITEM_INT format
 * @warning Invalid sequence numbers or source mismatches trigger transfer abort
 */
void handle_mission_item(const mavlink_message_t &msg,
                        const mavlink_mission_item_int_t &cmd);
```

#### Mission Management

```cpp
/**
 * @brief Handle mission clear all command
 * 
 * @details Processes MISSION_CLEAR_ALL messages to remove all stored mission items
 *          of the protocol's type. Cancels any ongoing transfers before clearing
 *          storage.
 * 
 * @param[in] link      MAVLink connection requesting clear operation
 * @param[in] msg       Raw MAVLink message for response routing
 * 
 * @post All mission items of this type removed from storage
 * @post MISSION_ACK sent with operation result
 * 
 * @note Operation is irreversible - cleared items cannot be recovered
 * @warning Cancels ongoing transfers which may result in partial data loss
 */
void handle_mission_clear_all(const GCS_MAVLINK &link,
                             const mavlink_message_t &msg);

/**
 * @brief Update protocol state and handle timeouts
 * 
 * @details Main update loop for protocol state management. Monitors transfer
 *          timeouts, manages retry attempts, and handles protocol cleanup.
 *          Must be called regularly during active transfers.
 * 
 * @note Called automatically by GCS_MAVLINK main loop at 50Hz
 * @note Timeout period: 8000ms for complete transfer, 1000ms for individual items
 * 
 * @warning Transfer timeout triggers automatic cleanup and resource deallocation
 */
void update();

/**
 * @brief Send queued item requests
 * 
 * @details Transmits pending MISSION_REQUEST_INT messages to GCS during upload
 *          operations. Implements rate limiting and retry logic for reliable
 *          transfer operation.
 * 
 * @note Called automatically by message scheduler based on link capacity
 * @note Respects link slowdown settings for bandwidth-limited connections
 */
void queued_request_send();
```

#### Protocol Information

```cpp
/**
 * @brief Check if protocol is active on specified link
 * 
 * @param[in] _link     MAVLink connection to check
 * @return true if this protocol is actively using the specified link
 * 
 * @note Used for preventing concurrent operations on same communication channel
 */
bool active_link_is(const GCS_MAVLINK *_link) const;

/**
 * @brief Get protocol mission type identifier
 * 
 * @return MAV_MISSION_TYPE enumeration value for this protocol
 * 
 * @note Pure virtual method - must be implemented by derived classes
 * @note Values: MAV_MISSION_TYPE_MISSION, MAV_MISSION_TYPE_RALLY, MAV_MISSION_TYPE_FENCE
 */
virtual MAV_MISSION_TYPE mission_type() const = 0;

/**
 * @brief Send protocol compatibility warning
 * 
 * @details Issues one-time warning when GCS sends MISSION_ITEM instead of
 *          preferred MISSION_ITEM_INT format. Helps improve protocol usage.
 * 
 * @note Warning sent only once per transfer to avoid message spam
 */
void send_mission_item_warning();
```

### Protected Interface Methods

```cpp
/**
 * @brief Get next item request message ID
 * 
 * @return ap_message enumeration value for requesting next mission item
 * 
 * @note Pure virtual method - implemented by derived classes
 * @note Returns protocol-specific message types for proper request routing
 */
virtual ap_message next_item_ap_message_id() const = 0;

/**
 * @brief Clear all items from storage
 * 
 * @return true if all items successfully cleared, false on error
 * 
 * @note Pure virtual method - implemented by derived classes
 * @note Must handle protocol-specific storage mechanisms
 */
virtual bool clear_all_items() = 0;
```

### Private Virtual Interface

```cpp
/**
 * @brief Truncate mission to specified count
 * 
 * @param[in] packet    MISSION_COUNT message with target item count
 * 
 * @note Pure virtual method - implemented by derived classes
 * @note Must reduce item count without exceeding current storage size
 */
virtual void truncate(const mavlink_mission_count_t &packet) = 0;

/**
 * @brief Get mission item by sequence number
 * 
 * @param[in]  seq          Item sequence number (0-based)
 * @param[out] ret_packet   Mission item data in MAVLink format
 * @return MAV_MISSION_RESULT indicating success or specific error
 * 
 * @note Pure virtual method - implemented by derived classes
 * @note Must validate sequence number and populate all required fields
 */
virtual MAV_MISSION_RESULT get_item(uint16_t seq,
                                   mavlink_mission_item_int_t &ret_packet) = 0;

/**
 * @brief Get current item count
 * 
 * @return Number of items currently stored
 * 
 * @note Pure virtual method - implemented by derived classes
 */
virtual uint16_t item_count() const = 0;

/**
 * @brief Get maximum storable item count
 * 
 * @return Maximum number of items that can be stored
 * 
 * @note Pure virtual method - implemented by derived classes
 * @note Used for upload validation and storage allocation
 */
virtual uint16_t max_items() const = 0;

/**
 * @brief Replace existing mission item
 * 
 * @param[in] mission_item_int  New mission item data
 * @return MAV_MISSION_RESULT indicating success or specific error
 * 
 * @note Pure virtual method - implemented by derived classes
 * @note Used during partial mission updates
 */
virtual MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t &mission_item_int) = 0;

/**
 * @brief Append new mission item
 * 
 * @param[in] mission_item_int  Mission item data to append
 * @return MAV_MISSION_RESULT indicating success or specific error
 * 
 * @note Pure virtual method - implemented by derived classes
 * @note Used during full mission uploads
 */
virtual MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t &mission_item_int) = 0;
```

### Resource Management

```cpp
/**
 * @brief Allocate resources for receiving mission items
 * 
 * @param[in] count     Number of items to be received
 * @return MAV_MISSION_RESULT indicating allocation success or failure
 * 
 * @note Default implementation returns MAV_MISSION_ACCEPTED
 * @note Override for protocols requiring temporary storage allocation
 */
virtual MAV_MISSION_RESULT allocate_receive_resources(const uint16_t count);

/**
 * @brief Allocate resources for partial mission updates
 * 
 * @return MAV_MISSION_RESULT indicating allocation success or failure
 * 
 * @note Default implementation returns MAV_MISSION_ACCEPTED
 * @note Override for protocols requiring special update handling
 */
virtual MAV_MISSION_RESULT allocate_update_resources();

/**
 * @brief Free allocated upload resources
 * 
 * @note Default implementation performs no action
 * @note Override for protocols that allocate temporary storage
 */
virtual void free_upload_resources();
```

### Transfer Lifecycle Methods

```cpp
/**
 * @brief Complete mission transfer
 * 
 * @param[in] _link     MAVLink connection completing transfer
 * @return MAV_MISSION_RESULT indicating completion success or failure
 * 
 * @note Default implementation returns MAV_MISSION_ACCEPTED
 * @note Override to perform protocol-specific completion actions
 */
virtual MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link);

/**
 * @brief Handle transfer timeout
 * 
 * @note Default implementation performs no action
 * @note Override to perform protocol-specific timeout cleanup
 */
virtual void timeout();
```

---

## MissionItemProtocol_Waypoints Implementation

### Class Declaration

```cpp
/**
 * @brief Mission protocol implementation for waypoint management
 * 
 * @details Handles transfer of mission waypoints between ArduPilot and Ground Control
 *          Stations using the MAVLink mission protocol. Integrates with the AP_Mission
 *          subsystem to provide comprehensive mission planning and execution capabilities.
 * 
 *          Supports all standard mission commands including navigation waypoints,
 *          condition commands, and DO commands. Implements special validation for
 *          DO_JUMP commands to prevent infinite loops and maintain mission integrity.
 * 
 * @note Waypoint storage is persistent across system reboots using EEPROM/Flash
 * @warning Mission changes take effect immediately and may affect ongoing autonomous operations
 */
class MissionItemProtocol_Waypoints : public MissionItemProtocol
```

### Constructor

```cpp
/**
 * @brief Construct waypoint protocol handler
 * 
 * @param[in] _mission  Reference to AP_Mission instance for waypoint storage
 * 
 * @note Mission reference must remain valid for protocol lifetime
 */
MissionItemProtocol_Waypoints(class AP_Mission &_mission);
```

### Protocol Implementation

```cpp
/**
 * @brief Get mission type identifier
 * 
 * @return MAV_MISSION_TYPE_MISSION indicating waypoint mission type
 */
MAV_MISSION_TYPE mission_type() const override;

/**
 * @brief Complete waypoint transfer
 * 
 * @details Finalizes waypoint upload by logging the complete mission and sending
 *          confirmation message to the GCS. Automatically triggers mission logging
 *          for flight analysis and debugging purposes.
 * 
 * @param[in] _link     MAVLink connection completing transfer
 * @return MAV_MISSION_ACCEPTED on successful completion
 * 
 * @post Mission logged to DataFlash for analysis
 * @post "Flight plan received" message sent to GCS
 */
MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;

/**
 * @brief Handle waypoint transfer timeout
 * 
 * @details Performs cleanup when GCS fails to complete waypoint transfer within
 *          the configured timeout period. No special action required for waypoints
 *          as AP_Mission handles storage internally.
 */
void timeout() override;

/**
 * @brief Truncate waypoint mission
 * 
 * @param[in] packet    MISSION_COUNT message with target waypoint count
 * 
 * @note Reduces stored waypoint count to specified value
 * @warning Truncated waypoints are permanently lost
 */
void truncate(const mavlink_mission_count_t &packet) override;
```

### Storage Operations

```cpp
/**
 * @brief Clear all stored waypoints
 * 
 * @return true if all waypoints successfully cleared, false on storage error
 * 
 * @note Removes all waypoints including HOME position
 * @warning Operation is irreversible - cleared waypoints cannot be recovered
 */
bool clear_all_items() override;

/**
 * @brief Append waypoint to mission
 * 
 * @details Adds new waypoint to end of mission with comprehensive validation.
 *          Performs special validation for DO_JUMP commands to prevent infinite
 *          loops and ensure target references are valid.
 * 
 * @param[in] mission_item_int  Waypoint data in MAVLink integer format
 * @return MAV_MISSION_RESULT indicating success or specific error condition
 * 
 * @pre Mission storage must have available capacity
 * @post On success: Waypoint added to persistent mission storage
 * @post On failure: Mission unchanged, appropriate error returned
 * 
 * @note DO_JUMP commands validated for target existence and loop prevention
 * @warning Invalid DO_JUMP targets trigger MAV_MISSION_ERROR
 */
MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t &mission_item_int) override;

/**
 * @brief Replace existing waypoint
 * 
 * @param[in] mission_item_int  New waypoint data
 * @return MAV_MISSION_RESULT indicating success or error
 * 
 * @note Used during partial mission updates
 * @note Validates waypoint content before replacement
 */
MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t &mission_item_int) override;

/**
 * @brief Retrieve waypoint by sequence number
 * 
 * @param[in]  seq          Waypoint sequence number (0-based)
 * @param[out] ret_packet   Waypoint data in MAVLink format
 * @return MAV_MISSION_RESULT indicating success or error
 * 
 * @pre Sequence number must be valid (0 <= seq < item_count())
 * @post On success: ret_packet populated with waypoint data
 * @post On failure: ret_packet unchanged, error code returned
 * 
 * @note HOME position (seq=0) always available for download
 * @note Waypoints retrieved from persistent EEPROM storage
 */
MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override;
```

### Information Methods

```cpp
/**
 * @brief Get current waypoint count
 * 
 * @return Number of waypoints currently stored in mission
 * 
 * @note Includes HOME position in count
 * @note Count reflects persistent storage state
 */
uint16_t item_count() const override;

/**
 * @brief Get maximum waypoint capacity
 * 
 * @return Maximum number of waypoints that can be stored
 * 
 * @note Capacity determined by available EEPROM/Flash storage
 * @note Typical capacity: 100-1000 waypoints depending on hardware
 */
uint16_t max_items() const override;

/**
 * @brief Get next item request message ID
 * 
 * @return MSG_NEXT_MISSION_REQUEST_WAYPOINTS for waypoint protocols
 */
ap_message next_item_ap_message_id() const override;
```

---

## MissionItemProtocol_Rally Implementation

### Class Declaration

```cpp
/**
 * @brief Mission protocol implementation for rally point management
 * 
 * @details Handles transfer of rally points between ArduPilot and Ground Control
 *          Stations. Rally points serve as alternate return locations during
 *          return-to-launch operations, providing flexibility for safe landing
 *          site selection.
 * 
 *          Integrates with the AP_Rally subsystem to manage rally point storage
 *          and retrieval. Rally points are particularly useful in environments
 *          where the original launch location may become unsuitable for landing.
 * 
 * @note Rally point support requires HAL_RALLY_ENABLED compilation flag
 * @note Rally points stored in persistent EEPROM with altitude and break settings
 */
class MissionItemProtocol_Rally : public MissionItemProtocol
```

### Constructor

```cpp
/**
 * @brief Construct rally point protocol handler
 * 
 * @param[in] _rally    Reference to AP_Rally instance for rally point storage
 * 
 * @note Rally reference must remain valid for protocol lifetime
 * @note Rally functionality requires HAL_RALLY_ENABLED configuration
 */
MissionItemProtocol_Rally(class AP_Rally &_rally);
```

### Protocol Implementation

```cpp
/**
 * @brief Get mission type identifier
 * 
 * @return MAV_MISSION_TYPE_RALLY indicating rally point mission type
 */
MAV_MISSION_TYPE mission_type() const override;

/**
 * @brief Complete rally point transfer
 * 
 * @details Finalizes rally point upload and validates stored rally points.
 *          Ensures rally point storage is properly synchronized with AP_Rally
 *          subsystem for immediate use in RTL operations.
 * 
 * @param[in] _link     MAVLink connection completing transfer
 * @return MAV_MISSION_ACCEPTED on successful completion
 * 
 * @post Rally points available for RTL operations
 * @post Rally point storage synchronized with AP_Rally subsystem
 */
MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;

/**
 * @brief Handle rally point transfer timeout
 * 
 * @details Performs cleanup when GCS fails to complete rally point transfer
 *          within timeout period. Ensures AP_Rally subsystem remains in
 *          consistent state after failed transfers.
 */
void timeout() override;

/**
 * @brief Truncate rally point list
 * 
 * @param[in] packet    MISSION_COUNT message with target rally point count
 * 
 * @note Reduces stored rally point count to specified value
 * @warning Truncated rally points are permanently lost
 */
void truncate(const mavlink_mission_count_t &packet) override;
```

### Storage Operations

```cpp
/**
 * @brief Clear all stored rally points
 * 
 * @return true if all rally points successfully cleared, false on storage error
 * 
 * @note Removes all rally points from persistent storage
 * @post RTL operations will use HOME position as default
 * @warning Operation is irreversible - cleared rally points cannot be recovered
 */
bool clear_all_items() override;

/**
 * @brief Append rally point
 * 
 * @param[in] mission_item_int  Rally point data in MAVLink format
 * @return MAV_MISSION_RESULT indicating success or error
 * 
 * @pre Rally point storage must have available capacity
 * @pre Rally point coordinates must be valid
 * @post On success: Rally point added to persistent storage
 * 
 * @note Rally points automatically converted to RallyLocation format
 * @note Altitude and break distance parameters validated during conversion
 */
MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t &mission_item_int) override;

/**
 * @brief Replace existing rally point
 * 
 * @param[in] mission_item_int  New rally point data
 * @return MAV_MISSION_RESULT indicating success or error
 * 
 * @note Used during partial rally point updates
 * @note Validates rally point parameters before replacement
 */
MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t &mission_item_int) override;

/**
 * @brief Retrieve rally point by sequence number
 * 
 * @param[in]  seq          Rally point sequence number (0-based)
 * @param[out] ret_packet   Rally point data in MAVLink format
 * @return MAV_MISSION_RESULT indicating success or error
 * 
 * @pre Sequence number must be valid (0 <= seq < item_count())
 * @post On success: ret_packet populated with rally point data
 * 
 * @note Rally points retrieved from persistent AP_Rally storage
 * @note Includes altitude, break distance, and position information
 */
MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override;
```

### Information Methods

```cpp
/**
 * @brief Get current rally point count
 * 
 * @return Number of rally points currently stored
 * 
 * @note Count reflects persistent AP_Rally storage state
 * @note Maximum rally points typically limited to 10-20 depending on hardware
 */
uint16_t item_count() const override;

/**
 * @brief Get maximum rally point capacity
 * 
 * @return Maximum number of rally points that can be stored
 * 
 * @note Capacity determined by AP_Rally configuration and storage limitations
 */
uint16_t max_items() const override;

/**
 * @brief Get next item request message ID
 * 
 * @return MSG_NEXT_MISSION_REQUEST_RALLY for rally point protocols
 */
ap_message next_item_ap_message_id() const override;
```

### Utility Methods

```cpp
/**
 * @brief Convert rally point to MAVLink format
 * 
 * @param[in]  seq          Rally point sequence number
 * @param[out] ret_packet   MAVLink mission item representation
 * @return true if conversion successful, false on error
 * 
 * @note Static method for external use by GCS and analysis tools
 * @note Converts RallyLocation format to mavlink_mission_item_int_t
 */
static bool get_item_as_mission_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet);

/**
 * @brief Convert MAVLink item to rally location
 * 
 * @param[in]  cmd          MAVLink mission item data
 * @param[out] ret          Rally location in AP_Rally format
 * @return MAV_MISSION_RESULT indicating conversion success or error
 * 
 * @note Static method for validating rally point data before storage
 * @note Validates altitude, break distance, and coordinate parameters
 */
static MAV_MISSION_RESULT convert_MISSION_ITEM_INT_to_RallyLocation(
    const mavlink_mission_item_int_t &cmd, 
    class RallyLocation &ret);
```

---

## MissionItemProtocol_Fence Implementation

### Class Declaration

```cpp
/**
 * @brief Mission protocol implementation for geofence management
 * 
 * @details Handles transfer of geofence items between ArduPilot and Ground Control
 *          Stations. Supports polygon geofences for defining flight boundaries,
 *          enabling autonomous enforcement of operational limits and safety zones.
 * 
 *          Integrates with the AC_Fence subsystem to provide comprehensive geofence
 *          management including polygon vertices, inclusion/exclusion zones, and
 *          altitude limits. Geofences are critical safety features that prevent
 *          vehicles from entering restricted airspace or areas.
 * 
 * @note Geofence items require temporary allocation during upload for validation
 * @warning Geofence changes affect safety systems and should be tested thoroughly
 */
class MissionItemProtocol_Fence : public MissionItemProtocol
```

### Constructor

```cpp
/**
 * @brief Construct geofence protocol handler
 * 
 * @param[in] fence     Reference to AC_Fence instance for geofence storage
 * 
 * @note Fence reference must remain valid for protocol lifetime
 */
MissionItemProtocol_Fence(class AC_Fence &fence);
```

### Protocol Implementation

```cpp
/**
 * @brief Get mission type identifier
 * 
 * @return MAV_MISSION_TYPE_FENCE indicating geofence mission type
 */
MAV_MISSION_TYPE mission_type() const override;

/**
 * @brief Complete geofence transfer
 * 
 * @details Finalizes geofence upload by validating polygon integrity and
 *          updating AC_Fence subsystem. Performs comprehensive validation
 *          of polygon closure, vertex ordering, and fence parameters.
 * 
 * @param[in] _link     MAVLink connection completing transfer
 * @return MAV_MISSION_RESULT indicating completion success or validation error
 * 
 * @pre All geofence vertices must form valid closed polygons
 * @post On success: Geofences active and enforced by AC_Fence subsystem
 * @post On failure: Previous geofence configuration restored
 * 
 * @note Validates polygon closure and vertex count requirements
 * @warning Invalid polygons may be rejected during completion phase
 */
MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;

/**
 * @brief Handle geofence transfer timeout
 * 
 * @details Performs cleanup when GCS fails to complete geofence transfer.
 *          Deallocates temporary storage and ensures AC_Fence subsystem
 *          remains in consistent state.
 * 
 * @note Frees allocated polygon vertex storage
 * @note Restores previous geofence configuration if available
 */
void timeout() override;

/**
 * @brief Truncate geofence item list
 * 
 * @param[in] packet    MISSION_COUNT message with target fence item count
 * 
 * @note Reduces stored geofence item count to specified value
 * @warning Truncated geofence items may result in invalid polygons
 */
void truncate(const mavlink_mission_count_t &packet) override;
```

### Resource Management

```cpp
/**
 * @brief Allocate temporary storage for geofence upload
 * 
 * @param[in] count     Number of geofence items to be received
 * @return MAV_MISSION_RESULT indicating allocation success or memory error
 * 
 * @pre System must have sufficient memory for temporary polygon storage
 * @post On success: Temporary storage allocated for validation
 * @post On failure: No resources allocated, upload rejected
 * 
 * @note Allocates AC_PolyFenceItem array for upload validation
 * @note Memory freed automatically on transfer completion or timeout
 */
MAV_MISSION_RESULT allocate_receive_resources(const uint16_t count) override;

/**
 * @brief Allocate resources for partial geofence updates
 * 
 * @return MAV_MISSION_RESULT indicating allocation success or memory error
 * 
 * @note Allocates temporary storage for partial update validation
 */
MAV_MISSION_RESULT allocate_update_resources() override;

/**
 * @brief Free allocated geofence resources
 * 
 * @note Deallocates temporary polygon vertex storage
 * @note Called automatically on transfer completion or timeout
 */
void free_upload_resources() override;
```

### Storage Operations

```cpp
/**
 * @brief Clear all stored geofence items
 * 
 * @return true if all geofence items successfully cleared, false on error
 * 
 * @note Removes all polygon geofences from AC_Fence subsystem
 * @post Geofence enforcement disabled until new items uploaded
 * @warning Operation is irreversible - cleared geofences cannot be recovered
 */
bool clear_all_items() override;

/**
 * @brief Append geofence item
 * 
 * @param[in] mission_item_int  Geofence item data in MAVLink format
 * @return MAV_MISSION_RESULT indicating success or error
 * 
 * @pre Temporary storage must be allocated for upload
 * @pre Geofence item must be valid polygon vertex
 * @post On success: Item added to temporary storage for validation
 * 
 * @note Items validated for polygon compliance during upload
 * @note Final validation performed during complete() phase
 */
MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t &mission_item_int) override;

/**
 * @brief Replace existing geofence item
 * 
 * @param[in] mission_item_int  New geofence item data
 * @return MAV_MISSION_RESULT indicating success or error
 * 
 * @note Used during partial geofence updates
 * @note Validates item format and polygon requirements
 */
MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t &mission_item_int) override;

/**
 * @brief Retrieve geofence item by sequence number
 * 
 * @param[in]  seq          Geofence item sequence number (0-based)
 * @param[out] ret_packet   Geofence item data in MAVLink format
 * @return MAV_MISSION_RESULT indicating success or error
 * 
 * @pre Sequence number must be valid (0 <= seq < item_count())
 * @post On success: ret_packet populated with geofence vertex data
 * 
 * @note Geofence items retrieved from AC_Fence polygon storage
 * @note Includes polygon ID, vertex coordinates, and fence parameters
 */
MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override;
```

### Information Methods

```cpp
/**
 * @brief Get current geofence item count
 * 
 * @return Number of geofence items currently stored
 * 
 * @note Count includes all polygon vertices across all geofences
 * @note Count reflects active AC_Fence polygon storage
 */
uint16_t item_count() const override;

/**
 * @brief Get maximum geofence item capacity
 * 
 * @return Maximum number of geofence items that can be stored
 * 
 * @note Capacity determined by AC_Fence configuration and memory limits
 * @note Typical capacity: 50-200 vertices depending on available memory
 */
uint16_t max_items() const override;

/**
 * @brief Get next item request message ID
 * 
 * @return MSG_NEXT_MISSION_REQUEST_FENCE for geofence protocols
 */
ap_message next_item_ap_message_id() const override;
```

### Utility Methods

```cpp
/**
 * @brief Convert geofence item to MAVLink format
 * 
 * @param[in]  seq          Geofence item sequence number
 * @param[out] ret_packet   MAVLink mission item representation
 * @return true if conversion successful, false on error
 * 
 * @note Static method for external use by GCS and analysis tools
 * @note Converts AC_PolyFenceItem to mavlink_mission_item_int_t format
 */
static bool get_item_as_mission_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet);

/**
 * @brief Convert MAVLink item to polygon fence item
 * 
 * @param[in]  mission_item_int    MAVLink mission item data
 * @param[out] ret                AC_PolyFenceItem in fence format
 * @return MAV_MISSION_RESULT indicating conversion success or error
 * 
 * @note Static method for validating geofence data before storage
 * @note Validates polygon vertex format and coordinate parameters
 */
static MAV_MISSION_RESULT convert_MISSION_ITEM_INT_to_AC_PolyFenceItem(
    const mavlink_mission_item_int_t &mission_item_int, 
    class AC_PolyFenceItem &ret);
```

---

## Error Handling and Recovery

### Error Codes

The mission protocol system uses standard MAVLink result codes for comprehensive error reporting:

| Result Code | Description | Recovery Action |
|-------------|-------------|-----------------|
| `MAV_MISSION_ACCEPTED` | Operation completed successfully | Continue normal operation |
| `MAV_MISSION_ERROR` | Generic error or validation failure | Retry with corrected data |
| `MAV_MISSION_UNSUPPORTED_FRAME` | Coordinate frame not supported | Use supported frame (MAV_FRAME_GLOBAL_INT) |
| `MAV_MISSION_UNSUPPORTED` | Command or operation not supported | Use alternative command |
| `MAV_MISSION_NO_SPACE` | Storage capacity exceeded | Reduce item count or clear existing items |
| `MAV_MISSION_INVALID` | Invalid parameter or data format | Correct parameter values |
| `MAV_MISSION_INVALID_PARAM1-7` | Specific parameter validation error | Fix indicated parameter |
| `MAV_MISSION_INVALID_SEQUENCE` | Sequence number out of range | Use valid sequence number |
| `MAV_MISSION_DENIED` | Operation denied due to system state | Wait for appropriate system state |

### Timeout Management

**Transfer Timeout Handling:**
```cpp
/**
 * @brief Transfer timeout configuration
 * 
 * @details The protocol implements comprehensive timeout management to handle
 *          communication failures and unresponsive GCS systems:
 * 
 * - Overall transfer timeout: 8000ms from first item request
 * - Individual item timeout: 1000ms + link slowdown adjustment
 * - Automatic retry with exponential backoff for reliable operation
 * - Resource cleanup on timeout to prevent memory leaks
 * 
 * @note Timeout values automatically adjusted for slow communication links
 * @note Failed transfers trigger automatic cleanup and resource deallocation
 */
static const uint16_t upload_timeout_ms = 8000;  // Complete transfer timeout
static const uint32_t wp_recv_timeout_ms = 1000; // Individual item timeout
```

**Timeout Recovery Process:**
1. **Detection**: Update loop monitors time since last received item
2. **Retry**: Individual item requests retried with exponential backoff
3. **Cleanup**: Transfer state reset and temporary resources freed
4. **Notification**: Timeout event logged and GCS notified if connected

### Validation and Safety Checks

**Mission Item Validation:**
- Coordinate range checking (latitude: ±90°, longitude: ±180°)
- Altitude limits based on vehicle configuration and regulatory requirements
- Command parameter validation against MAVLink specification
- DO_JUMP command loop prevention and target validation
- Polygon closure validation for geofence items

**System State Validation:**
- Source system ID authentication to prevent command injection
- Sequence number validation to ensure proper transfer ordering
- Protocol version compatibility checks (MAVLink v1/v2)
- Concurrent transfer prevention to maintain data integrity

---

## Usage Examples

### Basic Waypoint Upload

```cpp
// Example: Handling waypoint upload from GCS
void example_waypoint_upload() {
    // 1. GCS sends MISSION_COUNT
    mavlink_mission_count_t count_packet;
    count_packet.count = 5;  // 5 waypoints to upload
    count_packet.target_system = mavlink_system.sysid;
    count_packet.target_component = mavlink_system.compid;
    count_packet.mission_type = MAV_MISSION_TYPE_MISSION;
    
    // Protocol handles count and requests first item
    waypoint_protocol.handle_mission_count(gcs_link, count_packet, msg);
    
    // 2. Protocol automatically requests MISSION_ITEM_INT[0]
    // 3. GCS sends waypoint data
    mavlink_mission_item_int_t item;
    item.seq = 0;
    item.command = MAV_CMD_NAV_WAYPOINT;
    item.target_system = mavlink_system.sysid;
    item.target_component = mavlink_system.compid;
    item.x = 474567890;  // Latitude * 1e7
    item.y = -1222567890; // Longitude * 1e7
    item.z = 100.0f;     // Altitude (meters)
    
    // Protocol validates and stores waypoint
    waypoint_protocol.handle_mission_item(msg, item);
    
    // 4. Process repeats for remaining waypoints
    // 5. Protocol automatically completes transfer and logs mission
}
```

### Rally Point Management

```cpp
// Example: Rally point download to GCS
void example_rally_download() {
    // 1. GCS requests rally point list
    mavlink_mission_request_list_t request;
    request.target_system = mavlink_system.sysid;
    request.target_component = mavlink_system.compid;
    request.mission_type = MAV_MISSION_TYPE_RALLY;
    
    // Protocol sends count and prepares for item requests
    rally_protocol.handle_mission_request_list(gcs_link, request, msg);
    
    // 2. GCS requests specific rally points
    mavlink_mission_request_int_t item_request;
    item_request.seq = 0;  // Request first rally point
    item_request.target_system = mavlink_system.sysid;
    item_request.target_component = mavlink_system.compid;
    item_request.mission_type = MAV_MISSION_TYPE_RALLY;
    
    // Protocol responds with rally point data
    rally_protocol.handle_mission_request_int(gcs_link, item_request, msg);
    
    // Rally point automatically converted to MAVLink format and transmitted
}
```

### Geofence Polygon Upload

```cpp
// Example: Uploading polygon geofence
void example_geofence_upload() {
    // 1. Prepare polygon vertices (minimum 3 for triangle)
    mavlink_mission_item_int_t vertices[4];
    
    // Vertex 0 (polygon start)
    vertices[0].command = MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION;
    vertices[0].seq = 0;
    vertices[0].x = 474567890;   // Latitude * 1e7
    vertices[0].y = -1222567890; // Longitude * 1e7
    vertices[0].param1 = 4;      // Total vertex count
    
    // Vertices 1-3 (continuing polygon)
    for (int i = 1; i < 4; i++) {
        vertices[i].command = MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION;
        vertices[i].seq = i;
        vertices[i].param1 = 4;  // Total vertex count
        // Set coordinates for each vertex...
    }
    
    // 2. Upload count to start transfer
    mavlink_mission_count_t count;
    count.count = 4;
    count.mission_type = MAV_MISSION_TYPE_FENCE;
    fence_protocol.handle_mission_count(gcs_link, count, msg);
    
    // 3. Send vertices as requested by protocol
    for (int i = 0; i < 4; i++) {
        fence_protocol.handle_mission_item(msg, vertices[i]);
    }
    
    // 4. Protocol validates polygon closure and activates geofence
}
```

### Error Handling Example

```cpp
// Example: Robust error handling during mission upload
void example_error_handling() {
    // Monitor transfer completion
    if (waypoint_protocol.receiving) {
        // Transfer in progress - monitor for timeout
        uint32_t elapsed = AP_HAL::millis() - transfer_start_time;
        if (elapsed > 8000) {
            // Transfer timeout - cleanup handled automatically
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission upload timeout");
            return;
        }
    }
    
    // Handle specific error cases
    MAV_MISSION_RESULT result = waypoint_protocol.append_item(mission_item);
    switch (result) {
        case MAV_MISSION_ACCEPTED:
            // Success - continue normal processing
            break;
            
        case MAV_MISSION_NO_SPACE:
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission storage full");
            // Could suggest clearing existing mission
            break;
            
        case MAV_MISSION_INVALID_PARAM1:
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Invalid waypoint parameter");
            // Provide specific guidance on parameter limits
            break;
            
        case MAV_MISSION_INVALID_SEQUENCE:
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Waypoint sequence error");
            // Request GCS to restart upload from beginning
            break;
            
        default:
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission upload failed");
            // Generic error handling
            break;
    }
}
```

---

## Performance Considerations

### Memory Usage

**Protocol Instance Memory:**
- Base protocol: ~100 bytes per instance (timeout tracking, transfer state)
- Waypoint protocol: Minimal overhead (references existing AP_Mission storage)
- Rally protocol: Small overhead for rally point management
- Fence protocol: Variable overhead based on polygon complexity during uploads

**Temporary Allocation:**
- Geofence uploads require temporary storage for validation: ~20 bytes per vertex
- Memory automatically freed on transfer completion or timeout
- Maximum concurrent allocation limited by available heap space

### Transfer Performance

**Typical Transfer Rates:**
- Waypoint upload: 2-5 items per second (depending on link speed)
- Rally point upload: 5-10 items per second (smaller data size)
- Geofence upload: 3-8 vertices per second (validation overhead)

**Optimization Guidelines:**
- Use MISSION_ITEM_INT instead of MISSION_ITEM for improved precision
- Batch partial updates when possible to reduce transfer overhead
- Monitor link quality and adjust timeout parameters for unreliable connections
- Prefer smaller polygon geofences to reduce validation complexity

### Real-time Impact

**Control Loop Impact:**
- Mission protocol processing occurs in GCS communication task (lower priority)
- No impact on critical flight control loops (400-8000Hz)
- Timeout monitoring adds minimal CPU overhead (~0.1% at 50Hz update rate)

**Storage Performance:**
- EEPROM writes are deferred to minimize real-time impact
- Mission changes may take 100-500ms to persist depending on storage type
- Critical flight operations continue normally during mission transfers

---

## Integration Notes

### AP_Mission Integration

The waypoint protocol directly integrates with AP_Mission for seamless mission management:
- Mission storage handled transparently by AP_Mission EEPROM subsystem
- Automatic mission validation and parameter range checking
- Integration with autonomous navigation systems for mission execution
- Support for complex mission commands including conditional logic and DO commands

### AP_Rally Integration

Rally point protocol provides seamless RTL location management:
- Rally points automatically considered during return-to-launch operations
- Distance-based rally point selection for optimal landing site choice
- Integration with battery failsafe systems for emergency landing procedures
- Persistent rally point storage with automatic system startup loading

### AC_Fence Integration

Geofence protocol enables comprehensive boundary management:
- Real-time polygon geofence enforcement during autonomous operations
- Integration with failsafe systems for boundary breach response
- Support for multiple geofence types (inclusion, exclusion, altitude limits)
- Dynamic geofence enable/disable through parameter system

### Ground Control Station Compatibility

The protocol system ensures broad GCS compatibility:
- Full MAVLink 2.0 compliance with backward compatibility for MAVLink 1.0
- Support for all major ground control stations (Mission Planner, QGroundControl, etc.)
- Automatic protocol version negotiation and capability detection
- Comprehensive error reporting with user-friendly messages

---

## References

### Source Code Files
- `libraries/GCS_MAVLink/MissionItemProtocol.h` - Abstract base class definition
- `libraries/GCS_MAVLink/MissionItemProtocol.cpp` - Base protocol implementation
- `libraries/GCS_MAVLink/MissionItemProtocol_Waypoints.h/.cpp` - Waypoint protocol implementation
- `libraries/GCS_MAVLink/MissionItemProtocol_Rally.h/.cpp` - Rally point protocol implementation
- `libraries/GCS_MAVLink/MissionItemProtocol_Fence.h/.cpp` - Geofence protocol implementation

### Related Documentation
- [MAVLink Mission Protocol](https://mavlink.io/en/services/mission.html) - Official MAVLink mission protocol specification
- [ArduPilot Mission Planning](https://ardupilot.org/copter/docs/mission-planning-and-analysis.html) - Mission planning user guide
- [Rally Point Documentation](https://ardupilot.org/copter/docs/rally-point.html) - Rally point configuration and usage
- [Geofence Setup Guide](https://ardupilot.org/copter/docs/geofencing.html) - Geofence configuration and safety considerations

### Integration Points
- `libraries/AP_Mission/AP_Mission.h` - Mission storage and execution subsystem
- `libraries/AP_Rally/AP_Rally.h` - Rally point management subsystem  
- `libraries/AC_Fence/AC_Fence.h` - Geofence enforcement subsystem
- `libraries/GCS_MAVLink/GCS.h` - Ground control station communication framework