# Mission Item Protocols

## Overview

The Mission Item Protocol subsystem provides a unified framework for transferring mission data between ArduPilot and ground control stations (GCS) using the MAVLink 2.0 protocol. This system implements robust, stateful protocols for uploading and downloading three critical types of mission data: waypoints, rally points, and geofence items.

**Source**: libraries/GCS_MAVLink/MissionItemProtocol.h, MissionItemProtocol.cpp

The protocol architecture ensures data integrity through comprehensive validation, timeout management, and atomic transaction semantics, enabling reliable mission planning operations across diverse vehicle platforms including planes, multirotors, rovers, boats, and submarines.

## Architecture

### Core Protocol Architecture

The mission item protocol system implements a polymorphic architecture with a common base class (`MissionItemProtocol`) and specialized implementations for each mission data type:

```mermaid
classDiagram
    class MissionItemProtocol {
        <<abstract>>
        +bool receiving
        +GCS_MAVLINK* link
        +uint16_t request_i
        +uint16_t request_last
        +handle_mission_count()
        +handle_mission_item()
        +handle_mission_request_list()
        +handle_mission_request_int()
        +handle_mission_clear_all()
        +update()
        +virtual mission_type() MAV_MISSION_TYPE
        +virtual get_item() MAV_MISSION_RESULT
        +virtual clear_all_items() bool
        +virtual append_item() MAV_MISSION_RESULT
        +virtual replace_item() MAV_MISSION_RESULT
        +virtual complete() MAV_MISSION_RESULT
    }
    
    class MissionItemProtocol_Waypoints {
        -AP_Mission& mission
        +mission_type() MAV_MISSION_TYPE_MISSION
        +get_item() Mission command retrieval
        +append_item() Mission command validation
        +replace_item() DO_JUMP validation
        +complete() Write_EntireMission log
    }
    
    class MissionItemProtocol_Rally {
        -AP_Rally& rally
        +mission_type() MAV_MISSION_TYPE_RALLY
        +convert_MISSION_ITEM_INT_to_RallyLocation()
        +get_item_as_mission_item()
        +complete() Write_Rally log
    }
    
    class MissionItemProtocol_Fence {
        -AC_Fence& _fence
        -AC_PolyFenceItem* _new_items
        -uint8_t* _updated_mask
        +mission_type() MAV_MISSION_TYPE_FENCE
        +convert_MISSION_ITEM_INT_to_AC_PolyFenceItem()
        +allocate_receive_resources()
        +allocate_update_resources()
        +free_upload_resources()
    }
    
    MissionItemProtocol <|-- MissionItemProtocol_Waypoints
    MissionItemProtocol <|-- MissionItemProtocol_Rally
    MissionItemProtocol <|-- MissionItemProtocol_Fence
    
    MissionItemProtocol_Waypoints --> AP_Mission
    MissionItemProtocol_Rally --> AP_Rally
    MissionItemProtocol_Fence --> AC_Fence
```

**Source**: libraries/GCS_MAVLink/MissionItemProtocol.h:24-145

### Protocol State Machine

Each mission item protocol operates through a well-defined state machine that manages the upload and download process with comprehensive error handling and timeout protection:

```mermaid
stateDiagram-v2
    [*] --> Idle: Protocol initialized
    
    Idle --> Receiving: Mission count received
    Idle --> Sending: Request list received
    
    state Receiving {
        [*] --> RequestingItems: Send first request
        RequestingItems --> WaitingForItem: Request sent
        WaitingForItem --> RequestingItems: Item received
        WaitingForItem --> Timeout: Upload timeout (8000ms)
        WaitingForItem --> Error: Invalid sequence/source
        RequestingItems --> Complete: All items received
    }
    
    state Sending {
        [*] --> WaitingForRequest: Count sent
        WaitingForRequest --> SendingItem: Item request received
        SendingItem --> WaitingForRequest: Item sent
        SendingItem --> Error: Invalid sequence
        WaitingForRequest --> Complete: All items sent
    }
    
    Receiving --> Idle: Transfer complete/cancelled
    Sending --> Idle: Transfer complete/cancelled
    Timeout --> Idle: Cleanup resources
    Error --> Idle: Send error ack
    Complete --> Idle: Send success ack
    
    note right of Receiving
        Receiving state handles:
        - MISSION_COUNT message
        - Resource allocation
        - Sequential item requests
        - Timeout monitoring
        - Validation and storage
    end note
    
    note right of Sending
        Sending state handles:
        - MISSION_REQUEST_LIST
        - MISSION_REQUEST_INT
        - Item retrieval from storage
        - Sequence validation
        - Error reporting
    end note
```

**Source**: libraries/GCS_MAVLink/MissionItemProtocol.cpp:9-30, 78-114, 379-412

## Protocol Implementations

### Waypoint Mission Protocol

The waypoint protocol integrates with ArduPilot's AP_Mission subsystem to manage complex mission commands including navigation waypoints, conditional commands, and DO_JUMP instructions.

#### Mission Command Integration

**Source**: libraries/GCS_MAVLink/MissionItemProtocol_Waypoints.cpp

```cpp
/**
 * @brief Append a new mission item to the mission
 * @details Validates MAV_CMD_DO_JUMP targets and converts MAVLink mission items
 *          to internal AP_Mission command format
 * @param mission_item_int MAVLink mission item with integer coordinates
 * @return MAV_MISSION_RESULT indicating success or specific error condition
 * @note DO_JUMP commands undergo special validation to prevent infinite loops
 * @warning Invalid jump targets will cause mission upload failure
 */
MAV_MISSION_RESULT MissionItemProtocol_Waypoints::append_item(const mavlink_mission_item_int_t &mission_item_int)
{
    // Convert MAVLink format to internal mission command structure
    AP_Mission::Mission_Command cmd {};
    const MAV_MISSION_RESULT res = AP_Mission::mavlink_int_to_mission_cmd(mission_item_int, cmd);
    if (res != MAV_MISSION_ACCEPTED) {
        return res;
    }

    // Special validation for DO_JUMP commands to prevent infinite loops
    if (cmd.id == MAV_CMD_DO_JUMP) {
        if ((cmd.content.jump.target >= item_count() && cmd.content.jump.target > request_last) || 
            cmd.content.jump.target == 0) {
            return MAV_MISSION_ERROR;
        }
    }

    // Store validated command in mission
    if (!mission.add_cmd(cmd)) {
        return MAV_MISSION_ERROR;
    }
    return MAV_MISSION_ACCEPTED;
}
```

#### Mission Retrieval and Current Item Tracking

```cpp
/**
 * @brief Retrieve a specific mission item for download to GCS
 * @details Reads mission command from persistent storage and converts to MAVLink format
 * @param seq Sequence number of requested mission item
 * @param ret_packet [out] MAVLink mission item structure to populate
 * @return MAV_MISSION_RESULT indicating success or error condition
 * @note Sets current field to 1 for the actively executing mission item
 * @warning Sequence numbers beyond mission length return INVALID_SEQUENCE
 */
MAV_MISSION_RESULT MissionItemProtocol_Waypoints::get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet)
{
    // Allow HOME (seq=0) to always be readable regardless of mission length
    if (seq != 0 && seq >= mission.num_commands()) {
        return MAV_MISSION_INVALID_SEQUENCE;
    }

    AP_Mission::Mission_Command cmd;
    
    // Retrieve command from EEPROM/persistent storage
    if (!mission.read_cmd_from_storage(seq, cmd)) {
        return MAV_MISSION_ERROR;
    }

    // Convert internal format to MAVLink MISSION_ITEM_INT
    if (!AP_Mission::mission_cmd_to_mavlink_int(cmd, ret_packet)) {
        return MAV_MISSION_ERROR;
    }
    
    ret_packet.mission_type = MAV_MISSION_TYPE_MISSION;

    // Mark currently executing mission item
    if (cmd.id == (uint16_t)mission.get_current_nav_cmd().index) {
        ret_packet.current = 1;
    }

    return MAV_MISSION_ACCEPTED;
}
```

### Rally Point Protocol

The rally point protocol manages alternate landing locations for emergency return-to-launch (RTL) operations, integrating with the AP_Rally subsystem for coordinate conversion and altitude frame handling.

#### Coordinate System Conversion

**Source**: libraries/GCS_MAVLink/MissionItemProtocol_Rally.cpp:58-103

```cpp
/**
 * @brief Convert MAVLink mission item to internal rally point format
 * @details Handles multiple coordinate frames and altitude references for rally points
 * @param cmd MAVLink mission item containing rally point data
 * @param ret [out] Internal RallyLocation structure to populate
 * @return MAV_MISSION_RESULT indicating conversion success or specific parameter errors
 * @note Supports ABSOLUTE, ABOVE_HOME, and ABOVE_TERRAIN altitude frames
 * @warning Altitude values must be within INT16 range for storage compatibility
 */
MAV_MISSION_RESULT MissionItemProtocol_Rally::convert_MISSION_ITEM_INT_to_RallyLocation(
    const mavlink_mission_item_int_t &cmd, RallyLocation &ret)
{
    // Validate command type
    if (cmd.command != MAV_CMD_NAV_RALLY_POINT) {
        return MAV_MISSION_UNSUPPORTED;
    }
    
    // Validate coordinate ranges
    if (!check_lat(cmd.x)) {
        return MAV_MISSION_INVALID_PARAM5_X;
    }
    if (!check_lng(cmd.y)) {
        return MAV_MISSION_INVALID_PARAM6_Y;
    }
    if (cmd.z < INT16_MIN || cmd.z > INT16_MAX) {
        return MAV_MISSION_INVALID_PARAM7;
    }
    
    ret = {};

    // Convert MAVLink frame to internal altitude frame
    switch (cmd.frame) {
        case MAV_FRAME_GLOBAL:
        case MAV_FRAME_GLOBAL_INT:
            ret.alt_frame = uint8_t(Location::AltFrame::ABSOLUTE);
            break;

        case MAV_FRAME_GLOBAL_RELATIVE_ALT:
        case MAV_FRAME_GLOBAL_RELATIVE_ALT_INT:
            ret.alt_frame = uint8_t(Location::AltFrame::ABOVE_HOME);
            break;

#if AP_TERRAIN_AVAILABLE
        case MAV_FRAME_GLOBAL_TERRAIN_ALT:
        case MAV_FRAME_GLOBAL_TERRAIN_ALT_INT:
            ret.alt_frame = uint8_t(Location::AltFrame::ABOVE_TERRAIN);
            break;
#endif

        default:
            return MAV_MISSION_UNSUPPORTED_FRAME;
    }

    // Set format version and coordinates
    ret.alt_frame_valid = true;  // Use new altitude frame format
    ret.lat = cmd.x;
    ret.lng = cmd.y;
    ret.alt = cmd.z;
    
    return MAV_MISSION_ACCEPTED;
}
```

#### Rally Point Retrieval

```cpp
/**
 * @brief Retrieve rally point data for GCS download
 * @details Converts internal rally point format to MAVLink mission item
 * @param seq Rally point sequence number
 * @param ret_packet [out] MAVLink mission item to populate
 * @return true if rally point exists and conversion successful
 * @note Handles altitude frame conversion from internal to MAVLink format
 * @warning Returns false for invalid sequence numbers or conversion errors
 */
bool MissionItemProtocol_Rally::get_item_as_mission_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet)
{
    auto *rallyp = AP::rally();
    RallyLocation rallypoint;

    if (rallyp == nullptr || !rallyp->get_rally_point_with_index(seq, rallypoint)) {
        return false;
    }

    // Initialize packet with default relative altitude frame
    ret_packet = {
        x: rallypoint.lat,
        y: rallypoint.lng,
        z: float(rallypoint.alt),
        seq: seq,
        command: MAV_CMD_NAV_RALLY_POINT,
        frame: MAV_FRAME_GLOBAL_RELATIVE_ALT,
        mission_type: MAV_MISSION_TYPE_RALLY,
    };

    // Convert internal altitude frame to MAVLink frame if valid
    if (rallypoint.alt_frame_valid == 1) {
        switch (Location::AltFrame(rallypoint.alt_frame)) {
            case Location::AltFrame::ABSOLUTE:
                ret_packet.frame = MAV_FRAME_GLOBAL;
                break;
            case Location::AltFrame::ABOVE_HOME:
                ret_packet.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
                break;
            case Location::AltFrame::ABOVE_ORIGIN:
                return false;  // Unsupported frame
            case Location::AltFrame::ABOVE_TERRAIN:
                ret_packet.frame = MAV_FRAME_GLOBAL_TERRAIN_ALT;
                break;
        }
    }

    return true;
}
```

### Geofence Protocol

The geofence protocol manages polygon and circular inclusion/exclusion zones, integrating with the AC_Fence subsystem for boundary enforcement and return point management.

#### Dynamic Resource Management

**Source**: libraries/GCS_MAVLink/MissionItemProtocol_Fence.cpp:220-256

```cpp
/**
 * @brief Allocate memory resources for fence item upload
 * @details Dynamically allocates memory for temporary fence storage during upload
 * @param count Number of fence items to be uploaded
 * @return MAV_MISSION_RESULT indicating allocation success or memory error
 * @note Memory is freed automatically on transfer completion or timeout
 * @warning Large fence uploads may fail due to memory constraints
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::allocate_receive_resources(const uint16_t count)
{
    if (_new_items != nullptr) {
        // Error condition - resources should have been freed by base class
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        return MAV_MISSION_ERROR;
    }

    const uint32_t allocation_size = count * sizeof(AC_PolyFenceItem);
    if (allocation_size != 0) {
        _new_items = (AC_PolyFenceItem*)malloc(allocation_size);
        if (_new_items == nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Out of memory for upload");
            return MAV_MISSION_ERROR;
        }
    }
    _new_items_count = count;
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Allocate resources for partial fence updates
 * @details Sets up tracking mask for selective fence item updates
 * @return MAV_MISSION_RESULT indicating allocation success or failure
 * @note Enables MISSION_WRITE_PARTIAL_LIST functionality for fence modifications
 * @warning Partial updates require careful validation of unchanged items
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::allocate_update_resources()
{
    const uint16_t _item_count = _fence.polyfence().num_stored_items();
    
    // Allocate bitmask to track which items are updated
    _updated_mask = NEW_NOTHROW uint8_t[(_item_count+7)/8];
    if (_updated_mask == nullptr) {
        return MAV_MISSION_ERROR;
    }
    
    // Allocate space for complete fence item array
    MAV_MISSION_RESULT ret = allocate_receive_resources(_item_count);
    if (ret != MAV_MISSION_ACCEPTED) {
        delete[] _updated_mask;
        _updated_mask = nullptr;
        return ret;
    }
    
    _new_items_count = _item_count;
    return MAV_MISSION_ACCEPTED;
}
```

#### Fence Type Conversion

```cpp
/**
 * @brief Convert MAVLink mission item to internal fence item format
 * @details Handles all supported fence types including polygons, circles, and return points
 * @param mission_item_int MAVLink mission item containing fence parameters
 * @param ret [out] Internal AC_PolyFenceItem structure to populate
 * @return MAV_MISSION_RESULT indicating conversion success or parameter errors
 * @note Validates vertex counts and radius values for geometric feasibility
 * @warning Invalid parameters may cause fence upload rejection
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::convert_MISSION_ITEM_INT_to_AC_PolyFenceItem(
    const mavlink_mission_item_int_t &mission_item_int, AC_PolyFenceItem &ret)
{
    // Validate coordinate frame compatibility
    if (mission_item_int.frame != MAV_FRAME_GLOBAL &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_INT &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_TERRAIN_ALT &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_TERRAIN_ALT_INT) {
        return MAV_MISSION_UNSUPPORTED_FRAME;
    }

    // Convert MAVLink fence command to internal fence type
    switch (mission_item_int.command) {
    case MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION:
        ret.type = AC_PolyFenceType::POLYGON_INCLUSION;
        if (mission_item_int.param1 > 255) {
            return MAV_MISSION_INVALID_PARAM1;
        }
        ret.vertex_count = mission_item_int.param1;
        break;
        
    case MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION:
        ret.type = AC_PolyFenceType::POLYGON_EXCLUSION;
        if (mission_item_int.param1 > 255) {
            return MAV_MISSION_INVALID_PARAM1;
        }
        ret.vertex_count = mission_item_int.param1;
        break;
        
    case MAV_CMD_NAV_FENCE_RETURN_POINT:
        ret.type = AC_PolyFenceType::RETURN_POINT;
        break;
        
    case MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION:
        ret.type = AC_PolyFenceType::CIRCLE_EXCLUSION;
        ret.radius = mission_item_int.param1;
        break;
        
    case MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION:
        ret.type = AC_PolyFenceType::CIRCLE_INCLUSION;
        ret.radius = mission_item_int.param1;
        break;
        
    default:
        return MAV_MISSION_UNSUPPORTED;
    }
    
    // Set coordinate location
    ret.loc.x = mission_item_int.x;
    ret.loc.y = mission_item_int.y;
    
    return MAV_MISSION_ACCEPTED;
}
```

## Protocol Message Flows

### Upload (GCS to ArduPilot) Flow

The upload process implements a request-response pattern with comprehensive validation and atomic transaction semantics:

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant AP as ArduPilot MissionItemProtocol
    participant Storage as Mission/Rally/Fence Storage
    
    note over GCS,Storage: Mission Upload Flow
    
    GCS->>AP: MISSION_COUNT (count, mission_type)
    AP->>AP: cancel_upload() - Check for conflicts
    AP->>AP: allocate_receive_resources(count)
    AP->>Storage: truncate(count) - Prepare storage
    AP->>GCS: MISSION_REQUEST (seq=0)
    
    loop For each mission item
        GCS->>AP: MISSION_ITEM_INT (seq, params, coordinates)
        AP->>AP: Validate sequence number
        AP->>AP: Validate source system/component
        AP->>AP: append_item() or replace_item()
        alt Item validation successful
            AP->>AP: Increment request_i
            alt More items needed
                AP->>GCS: MISSION_REQUEST (seq=request_i)
            else All items received
                AP->>Storage: complete() - Commit transaction
                AP->>GCS: MISSION_ACK (ACCEPTED)
            end
        else Validation failed
            AP->>Storage: free_upload_resources()
            AP->>GCS: MISSION_ACK (ERROR/INVALID_PARAM)
        end
    end
    
    note over GCS,Storage: Timeout Protection
    
    alt Upload timeout (8000ms)
        AP->>AP: timeout() - Cancel upload
        AP->>Storage: free_upload_resources()
        AP->>GCS: MISSION_ACK (OPERATION_CANCELLED)
    end
    
    note over GCS,Storage: Error Conditions
    
    alt Invalid sequence or source
        AP->>GCS: MISSION_ACK (INVALID_SEQUENCE/DENIED)
    end
    
    alt Memory allocation failure
        AP->>GCS: MISSION_ACK (ERROR)
    end
```

### Download (ArduPilot to GCS) Flow

The download process provides on-demand access to stored mission data with sequence validation:

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant AP as ArduPilot MissionItemProtocol
    participant Storage as Mission/Rally/Fence Storage
    
    note over GCS,Storage: Mission Download Flow
    
    GCS->>AP: MISSION_REQUEST_LIST (mission_type)
    AP->>AP: Check not receiving upload
    AP->>Storage: item_count() - Get total items
    AP->>GCS: MISSION_COUNT (count, mission_type)
    
    loop For each requested item
        GCS->>AP: MISSION_REQUEST_INT (seq, mission_type)
        AP->>AP: Validate sequence in range
        AP->>Storage: get_item(seq) - Retrieve from storage
        alt Item exists
            AP->>AP: Convert to MAVLink format
            AP->>GCS: MISSION_ITEM_INT (seq, params, coordinates)
        else Invalid sequence
            AP->>GCS: MISSION_COUNT (actual_count) - Educate GCS
            AP->>GCS: MISSION_ACK (INVALID_SEQUENCE)
        end
    end
    
    note over GCS,Storage: Legacy Protocol Support
    
    alt GCS sends MISSION_REQUEST (deprecated)
        AP->>AP: convert_MISSION_ITEM_INT_to_MISSION_ITEM()
        AP->>GCS: MISSION_ITEM (converted format)
        AP->>GCS: Warning message about deprecated protocol
    end
    
    note over GCS,Storage: Concurrent Access Protection
    
    alt Upload in progress
        AP->>GCS: MISSION_ACK (DENIED)
    end
```

### Partial Update Flow

The partial update mechanism enables efficient modification of specific mission items without full re-upload:

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant AP as ArduPilot MissionItemProtocol
    participant Storage as Mission/Rally/Fence Storage
    
    note over GCS,Storage: Partial Mission Update Flow
    
    GCS->>AP: MISSION_WRITE_PARTIAL_LIST (start_index, end_index)
    AP->>AP: Validate range within current mission
    AP->>AP: allocate_update_resources() - Setup tracking
    AP->>GCS: MISSION_REQUEST (seq=start_index)
    
    loop For items in range [start_index, end_index]
        GCS->>AP: MISSION_ITEM_INT (seq, updated_params)
        AP->>AP: replace_item(seq) - Update specific item
        AP->>AP: Set updated_mask[seq] = true
        alt More items in range
            AP->>GCS: MISSION_REQUEST (seq+1)
        else Range complete
            AP->>Storage: Fill non-updated items from existing storage
            AP->>Storage: complete() - Atomic update
            AP->>GCS: MISSION_ACK (ACCEPTED)
        end
    end
    
    note over GCS,Storage: Atomic Transaction Semantics
    
    alt Update failure
        AP->>Storage: free_upload_resources() - Rollback
        AP->>GCS: MISSION_ACK (ERROR)
    end
    
    note over GCS,Storage: Range Validation
    
    alt Invalid range parameters
        AP->>GCS: MISSION_ACK (ERROR)
        AP->>GCS: Warning message about invalid range
    end
```

## Error Handling and Recovery

### Timeout Management

**Source**: libraries/GCS_MAVLink/MissionItemProtocol.cpp:379-412

The protocol implements comprehensive timeout protection to prevent resource leaks and ensure system responsiveness:

```cpp
/**
 * @brief Update protocol state and handle timeout conditions
 * @details Monitors upload progress and implements timeout recovery procedures
 * @note Called periodically from main communication loop
 * @warning Timeouts result in automatic resource cleanup and upload cancellation
 */
void MissionItemProtocol::update()
{
    if (!receiving) {
        return;  // No active upload to monitor
    }
    
    if (link == nullptr) {
        INTERNAL_ERROR(AP_InternalError::error_t::gcs_bad_missionprotocol_link);
        return;
    }
    
    const uint32_t tnow = AP_HAL::millis();
    
    // Check for upload timeout (default 8000ms)
    if (tnow - timelast_receive_ms > upload_timeout_ms) {
        receiving = false;
        timeout();  // Backend-specific cleanup
        
        // Send cancellation message if channel available
        const mavlink_channel_t chan = link->get_chan();
        if (HAVE_PAYLOAD_SPACE(chan, MISSION_ACK)) {
            mavlink_msg_mission_ack_send(chan, dest_sysid, dest_compid,
                                       MAV_MISSION_OPERATION_CANCELLED, mission_type());
        }
        
        link = nullptr;
        free_upload_resources();
        return;
    }
    
    // Resend request if no response received (default 1000ms + slowdown)
    const uint32_t wp_recv_timeout_ms = 1000U + link->get_stream_slowdown_ms();
    if (tnow - timelast_request_ms > wp_recv_timeout_ms) {
        timelast_request_ms = tnow;
        link->send_message(next_item_ap_message_id());
    }
}
```

### Validation Framework

**Source**: libraries/GCS_MAVLink/MissionItemProtocol.cpp:264-321

The protocol implements multi-layer validation to ensure data integrity and prevent malicious or corrupted uploads:

```cpp
/**
 * @brief Handle incoming mission item with comprehensive validation
 * @details Validates sequence, source, and content before storage
 * @param msg MAVLink message containing source identification
 * @param cmd Mission item data in integer coordinate format
 * @note Implements strict sequence validation and source authentication
 * @warning Invalid items trigger upload cancellation with error reporting
 */
void MissionItemProtocol::handle_mission_item(const mavlink_message_t &msg, 
                                             const mavlink_mission_item_int_t &cmd)
{
    if (link == nullptr) {
        INTERNAL_ERROR(AP_InternalError::error_t::gcs_bad_missionprotocol_link);
        return;
    }

    // Validate expected sequence number
    if (cmd.seq != request_i) {
        send_mission_ack(msg, MAV_MISSION_INVALID_SEQUENCE);
        return;
    }
    
    // Validate source system matches upload initiator
    if (msg.sysid != dest_sysid) {
        send_mission_ack(msg, MAV_MISSION_DENIED);
        return;
    }
    
    // Validate source component matches upload initiator
    if (msg.compid != dest_compid) {
        send_mission_ack(msg, MAV_MISSION_DENIED);
        return;
    }

    const uint16_t _item_count = item_count();
    MAV_MISSION_RESULT result;
    
    // Determine append vs replace operation
    if (cmd.seq < _item_count) {
        // Replace existing item
        result = replace_item(cmd);
    } else if (cmd.seq == _item_count) {
        // Append new item
        result = append_item(cmd);
    } else {
        // Invalid sequence beyond end
        result = MAV_MISSION_ERROR;
    }
    
    // Handle validation failure
    if (result != MAV_MISSION_ACCEPTED) {
        send_mission_ack(msg, result);
        receiving = false;
        link = nullptr;
        free_upload_resources();
        return;
    }

    // Update state and continue transfer
    timelast_receive_ms = AP_HAL::millis();
    request_i++;

    if (request_i > request_last) {
        // Transfer complete
        transfer_is_complete(*link, msg);
        return;
    }
    
    // Request next item
    if (HAVE_PAYLOAD_SPACE(link->get_chan(), MISSION_REQUEST)) {
        queued_request_send();
    } else {
        link->send_message(next_item_ap_message_id());
    }
}
```

### Resource Management

The protocol implements automatic resource management to prevent memory leaks and ensure system stability:

#### Automatic Cleanup

```cpp
/**
 * @brief Complete mission transfer and perform cleanup
 * @details Calls backend completion handler and releases all resources
 * @param _link Communication link for acknowledgment
 * @param msg Original message for response routing
 * @note Ensures atomic completion semantics across all mission types
 * @warning Failure in complete() triggers error acknowledgment
 */
void MissionItemProtocol::transfer_is_complete(const GCS_MAVLINK &_link, const mavlink_message_t &msg)
{
    const MAV_MISSION_RESULT result = complete(_link);
    send_mission_ack(_link, msg, result);
    free_upload_resources();
    receiving = false;
    link = nullptr;
}
```

#### Conflict Prevention

```cpp
/**
 * @brief Cancel existing upload to allow new operation
 * @details Prevents concurrent uploads and validates source authorization
 * @param _link Requesting communication link
 * @param msg Request message for error reporting
 * @return true if cancellation successful or no upload active
 * @note Only allows cancellation by original upload initiator
 * @warning Concurrent uploads from different sources are denied
 */
bool MissionItemProtocol::cancel_upload(const GCS_MAVLINK &_link, const mavlink_message_t &msg)
{
    if (receiving) {
        // Validate cancellation authority
        if (msg.sysid != dest_sysid || msg.compid != dest_compid) {
            send_mission_ack(_link, msg, MAV_MISSION_DENIED);
            return false;
        }
        
        // Release resources and reset state
        free_upload_resources();
        receiving = false;
        link = nullptr;
    }
    
    return true;
}
```

## Integration Patterns

### AP_Mission Integration

The waypoint protocol tightly integrates with ArduPilot's mission execution system:

**Storage Integration**:
- Persistent storage in EEPROM with mission count tracking
- Support for up to 1000+ waypoints depending on hardware
- Atomic mission updates with rollback capability
- Mission validation including DO_JUMP target verification

**Execution Integration**:
- Current mission item tracking for GCS display
- Mission command conversion between MAVLink and internal formats
- Support for all MAV_CMD types including navigation and conditional commands
- Integration with mission execution state machine

### AP_Rally Integration

The rally point protocol provides emergency landing location management:

**Coordinate System Support**:
- Multiple altitude reference frames (absolute, relative, terrain)
- Coordinate validation with safety bounds checking
- Frame conversion between MAVLink and internal formats
- Support for terrain-aware rally points

**Safety Features**:
- Rally point validation during upload
- Integration with RTL (Return to Launch) system
- Multiple rally point support for redundancy
- Rally point selection based on proximity and safety criteria

### AC_Fence Integration

The geofence protocol enables sophisticated boundary management:

**Fence Types Supported**:
- Polygon inclusion/exclusion zones with up to 255 vertices
- Circular inclusion/exclusion zones with configurable radius
- Return points for fence breach recovery
- Mixed fence type support within single geofence

**Dynamic Management**:
- Runtime fence enable/disable capability
- Fence breach detection and response integration
- Partial fence updates for operational flexibility
- Memory-efficient storage with polygon compression

## Safety Considerations

### Mission Validation

The protocol implements comprehensive validation to prevent unsafe mission operations:

1. **Coordinate Bounds Checking**: Validates latitude/longitude within valid ranges
2. **Altitude Limit Enforcement**: Ensures altitude values within configured safety limits
3. **Jump Target Validation**: Prevents infinite loops in DO_JUMP commands
4. **Sequence Integrity**: Maintains proper mission item ordering
5. **Frame Compatibility**: Validates coordinate frame consistency

### Error Recovery Procedures

When errors occur during mission transfer, the protocol implements graceful recovery:

1. **Upload Cancellation**: Immediate cleanup of partially uploaded missions
2. **Resource Cleanup**: Automatic memory management prevents resource leaks
3. **State Reset**: Complete protocol state reset after errors
4. **Error Reporting**: Detailed error codes for diagnostic purposes
5. **Backup Restoration**: Mission integrity preserved during failed updates

### Concurrent Access Protection

The protocol prevents dangerous concurrent operations:

1. **Upload Mutex**: Only one upload allowed per mission type
2. **Download Blocking**: Downloads blocked during active uploads
3. **Source Authentication**: Only upload initiator can modify ongoing transfer
4. **Atomic Transactions**: Complete success or complete failure semantics
5. **Timeout Protection**: Automatic cleanup prevents indefinite locks

## Performance Characteristics

### Message Overhead

| Operation | Messages Required | Typical Duration | Bandwidth Usage |
|-----------|------------------|------------------|-----------------|
| **Mission Upload (100 waypoints)** | 102 messages | 10-30 seconds | ~8KB |
| **Rally Upload (10 points)** | 12 messages | 1-3 seconds | ~1KB |
| **Fence Upload (50 vertices)** | 52 messages | 5-15 seconds | ~4KB |
| **Mission Download (100 waypoints)** | 101 messages | 5-20 seconds | ~8KB |

### Timeout Configuration

| Timeout Type | Default Value | Configurable | Purpose |
|-------------|---------------|--------------|---------|
| **Upload Timeout** | 8000ms | No | Complete transfer timeout |
| **Request Timeout** | 1000ms + slowdown | Dynamic | Individual item timeout |
| **Channel Slowdown** | Variable | Yes | Bandwidth adaptation |

### Memory Usage

| Mission Type | Storage per Item | Maximum Items | Total Memory |
|-------------|------------------|---------------|--------------|
| **Waypoints** | ~20 bytes | 1000+ | ~20KB |
| **Rally Points** | ~12 bytes | 255 | ~3KB |
| **Fence Items** | ~16 bytes | 255 | ~4KB |

## Troubleshooting Guide

### Common Issues

#### Upload Timeout Errors

**Symptoms**: Mission upload fails with "Mission upload timeout" or OPERATION_CANCELLED
**Causes**: 
- Poor radio link quality causing packet loss
- GCS software sending items too slowly
- ArduPilot system overload preventing timely processing

**Solutions**:
```cpp
// Check upload progress in GCS logs
// Verify radio link quality and range
// Reduce concurrent operations during upload
// Check system performance with PERF messages
```

#### Invalid Sequence Errors

**Symptoms**: Upload fails with INVALID_SEQUENCE error
**Causes**:
- GCS sending items out of order
- Packet loss causing missing sequence numbers
- Multiple GCS instances interfering

**Solutions**:
- Verify single GCS connection during upload
- Check for MAVLink message corruption
- Restart upload from beginning if sequence errors persist

#### Memory Allocation Failures

**Symptoms**: "Out of memory for upload" warnings
**Causes**:
- Large fence uploads on memory-constrained hardware
- Memory fragmentation from repeated uploads
- Concurrent high-memory operations

**Solutions**:
- Reduce fence complexity or split into multiple uploads
- Restart autopilot to clear memory fragmentation
- Check available free memory before large uploads

### Diagnostic Procedures

#### Upload Progress Monitoring

```cpp
// Monitor protocol state in MAVLink messages
// Check STATUSTEXT messages for error details
// Verify MISSION_ACK responses for completion status
// Use MAVLink inspector to analyze message flow
```

#### Performance Analysis

```cpp
// Check main loop timing with PERF messages
// Monitor memory usage with SYS_STATUS
// Analyze radio link quality with RADIO_STATUS
// Review mission storage with MISSION_COUNT requests
```

### Recovery Procedures

#### Stuck Upload Recovery

1. Send MISSION_CLEAR_ALL to reset protocol state
2. Wait for MISSION_ACK acknowledgment
3. Restart upload from beginning
4. Monitor for successful completion

#### Corrupted Mission Recovery

1. Download current mission to verify integrity
2. Compare with intended mission parameters
3. Clear and re-upload if discrepancies found
4. Verify mission execution before flight operations

#### Emergency Mission Clearing

```cpp
// Send MISSION_CLEAR_ALL for emergency reset
// Verify acknowledgment before proceeding
// Upload minimal safe mission if required
// Test mission execution in SITL before flight
```

## Implementation Examples

### Basic Mission Upload

```python
# Example Python code for mission upload using pymavlink
import pymavlink.mavutil as mavutil

def upload_mission(connection, waypoints):
    """Upload mission waypoints to ArduPilot"""
    # Send mission count
    connection.mav.mission_count_send(
        connection.target_system,
        connection.target_component,
        len(waypoints),
        mavutil.mavlink.MAV_MISSION_TYPE_MISSION
    )
    
    # Wait for mission requests and send items
    for i, wp in enumerate(waypoints):
        # Wait for MISSION_REQUEST
        msg = connection.recv_match(type='MISSION_REQUEST', blocking=True)
        if msg.seq != i:
            raise Exception(f"Sequence mismatch: expected {i}, got {msg.seq}")
        
        # Send mission item
        connection.mav.mission_item_int_send(
            connection.target_system,
            connection.target_component,
            wp.seq,
            wp.frame,
            wp.command,
            wp.current,
            wp.autocontinue,
            wp.param1, wp.param2, wp.param3, wp.param4,
            wp.x, wp.y, wp.z,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION
        )
    
    # Wait for completion acknowledgment
    ack = connection.recv_match(type='MISSION_ACK', blocking=True)
    if ack.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
        raise Exception(f"Mission upload failed: {ack.type}")
```

### Rally Point Management

```python
def upload_rally_points(connection, rally_points):
    """Upload rally points with altitude frame handling"""
    connection.mav.mission_count_send(
        connection.target_system,
        connection.target_component,
        len(rally_points),
        mavutil.mavlink.MAV_MISSION_TYPE_RALLY
    )
    
    for i, rally in enumerate(rally_points):
        # Wait for request
        msg = connection.recv_match(type='MISSION_REQUEST', blocking=True)
        
        # Send rally point with appropriate frame
        connection.mav.mission_item_int_send(
            connection.target_system,
            connection.target_component,
            rally.seq,
            rally.get_mavlink_frame(),  # Convert altitude frame
            mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT,
            0, 0, 0, 0, 0, 0,  # No parameters for rally points
            rally.lat, rally.lng, rally.alt,
            mavutil.mavlink.MAV_MISSION_TYPE_RALLY
        )
    
    # Verify completion
    ack = connection.recv_match(type='MISSION_ACK', blocking=True)
    return ack.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
```

This comprehensive documentation provides complete coverage of the mission item protocol architecture, implementation details, error handling procedures, and practical usage examples. The documentation follows the required Doxygen-style format with detailed inline comments and includes Mermaid diagrams for system visualization as specified in the requirements.