#pragma once

#include "MissionItemProtocol.h"

/**
 * @brief Waypoint mission item protocol handler for MAVLink mission operations
 * 
 * @details This class implements the MAVLink mission protocol specifically for waypoint
 *          mission items (MAV_MISSION_TYPE_MISSION). It handles bidirectional transfer
 *          of waypoint missions between ground control stations and the vehicle,
 *          integrating with the AP_Mission system for autonomous navigation execution.
 *          
 *          The protocol supports mission upload from GCS to vehicle, mission download
 *          from vehicle to GCS, partial mission updates, and mission clearing operations.
 *          All operations are performed using MAVLink MISSION_ITEM_INT messages for
 *          precision waypoint coordinates.
 * 
 * @note This handler is responsible only for standard waypoint missions, not rally
 *       points, geofence items, or other specialized mission item types
 * @warning Mission operations can affect vehicle navigation safety - all waypoint
 *          uploads undergo validation before being committed to the active mission
 */
class MissionItemProtocol_Waypoints : public MissionItemProtocol {
public:
    /**
     * @brief Construct waypoint mission protocol handler
     * 
     * @details Initializes the waypoint mission protocol handler with a reference
     *          to the vehicle's AP_Mission system for mission storage and execution.
     *          The mission reference is used for all waypoint operations including
     *          storage, retrieval, validation, and execution control.
     * 
     * @param[in] _mission Reference to the vehicle's AP_Mission instance
     * 
     * @note The mission reference must remain valid for the lifetime of this object
     * @warning Ensure the AP_Mission instance is properly initialized before
     *          creating this protocol handler
     */
    MissionItemProtocol_Waypoints(class AP_Mission &_mission) :
        mission(_mission) {}

    /**
     * @brief Get the MAVLink mission type handled by this protocol
     * 
     * @details Returns MAV_MISSION_TYPE_MISSION to identify this handler as
     *          responsible for standard waypoint mission operations. This type
     *          distinguishes waypoint missions from rally points, geofence items,
     *          or other specialized mission item types in the MAVLink protocol.
     * 
     * @return MAV_MISSION_TYPE_MISSION indicating waypoint mission handling
     * 
     * @note This method is called by the base protocol to route incoming
     *       MAVLink mission messages to the appropriate handler
     */
    MAV_MISSION_TYPE mission_type() const override {
        return MAV_MISSION_TYPE_MISSION;
    }

    /**
     * @brief Complete waypoint mission upload and commit to active mission
     * 
     * @details Called by the base protocol after all waypoints have been successfully
     *          received from the ground control station. This method performs final
     *          validation of the complete mission, commits the waypoints to the active
     *          mission if valid, and notifies the navigation system of the new mission.
     *          
     *          The method validates mission continuity, waypoint parameters, and
     *          ensures the mission is safe for autonomous execution. If validation
     *          fails, the upload is rejected and the previous mission remains active.
     * 
     * @param[in] _link The MAVLink communication link used for the final item transfer
     * 
     * @return MAV_MISSION_RESULT indicating success or specific failure reason
     * @retval MAV_MISSION_ACCEPTED Mission successfully uploaded and activated
     * @retval MAV_MISSION_INVALID Mission validation failed
     * @retval MAV_MISSION_ERROR System error during mission commitment
     * 
     * @note This method triggers mission change notifications to all navigation subsystems
     * @warning Mission activation immediately affects autonomous navigation behavior
     *          and flight path planning - ensure vehicle is in appropriate mode
     */
    MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;
    
    /**
     * @brief Handle timeout during waypoint mission upload
     * 
     * @details Called by the base protocol when the ground control station fails
     *          to complete a waypoint mission upload within the timeout period.
     *          This method performs cleanup of any partially received mission data
     *          and ensures the vehicle returns to a consistent state.
     *          
     *          The timeout mechanism prevents incomplete missions from being
     *          accidentally activated and ensures system stability when GCS
     *          communication is interrupted during upload operations.
     * 
     * @note The previous active mission remains unchanged after timeout
     * @warning Frequent upload timeouts may indicate communication link issues
     *          that could affect flight safety
     */
    void timeout() override;
    
    /**
     * @brief Truncate waypoint mission to specified number of items
     * 
     * @details Sets the absolute number of waypoint mission items by removing
     *          items beyond the specified count. The truncate operation can only
     *          reduce the mission length - it cannot extend a mission beyond its
     *          current size. This is used for partial mission updates and mission
     *          editing operations initiated by ground control stations.
     * 
     * @param[in] packet MAVLink mission count packet specifying new mission length
     * 
     * @note The truncated mission items are permanently removed from storage
     * @warning Truncating an active mission may affect ongoing autonomous navigation
     *          - ensure vehicle is in appropriate mode before truncation
     * @warning New mission count must be ≤ current count (cannot truncate to longer list)
     */
    void truncate(const mavlink_mission_count_t &packet) override;

protected:

    /**
     * @brief Clear all waypoint mission items from vehicle storage
     * 
     * @details Removes all waypoint mission items from the vehicle's mission storage,
     *          effectively clearing the active mission. This operation is typically
     *          performed as part of mission upload preparation or when explicitly
     *          requested by ground control stations via MISSION_CLEAR_ALL commands.
     *          
     *          The method ensures proper cleanup of mission storage, updates mission
     *          counters, and notifies navigation subsystems of the mission clearing.
     * 
     * @return true if all items successfully cleared, false on storage error
     * 
     * @note Clearing the mission stops any active autonomous navigation
     * @warning This operation immediately affects flight behavior if vehicle is
     *          in autonomous modes - ensure appropriate flight mode before clearing
     * @warning Return value must be checked - storage errors could leave mission
     *          in inconsistent state
     */
    bool clear_all_items() override WARN_IF_UNUSED;

    /**
     * @brief Get the AP message ID for requesting next waypoint item
     * 
     * @details Returns the AP_Message enumeration value used by the GCS subsystem
     *          to request the next required waypoint from the ground control station
     *          during mission upload operations. This message ID triggers the
     *          appropriate MAVLink MISSION_REQUEST_INT message transmission.
     *          
     *          The message routing system uses this ID to queue waypoint requests
     *          with proper prioritization and timing to ensure reliable mission
     *          upload completion.
     * 
     * @return MSG_NEXT_MISSION_REQUEST_WAYPOINTS for waypoint upload requests
     * 
     * @note This method enables protocol-specific message routing for mission uploads
     */
    ap_message next_item_ap_message_id() const override {
        return MSG_NEXT_MISSION_REQUEST_WAYPOINTS;
    }

private:
    /**
     * @brief Reference to the vehicle's mission management system
     * 
     * @details Direct reference to the AP_Mission instance that handles waypoint
     *          storage, validation, and execution for this vehicle. All waypoint
     *          protocol operations interact with this mission system to maintain
     *          consistency between MAVLink protocol handling and navigation execution.
     * 
     * @note This reference must remain valid for the protocol handler's lifetime
     */
    AP_Mission &mission;

    /**
     * @brief Append waypoint item to the end of stored mission
     * 
     * @details Called by the base class to add a received waypoint item to the end
     *          of the mission storage during upload operations. The method validates
     *          the waypoint parameters, checks storage capacity, and adds the item
     *          to the mission if valid. Invalid waypoints are rejected with
     *          appropriate error codes.
     *          
     *          Validation includes coordinate bounds checking, altitude limits,
     *          command parameter validation, and mission continuity verification.
     * 
     * @param[in] mission_item_int MAVLink mission item with integer coordinates
     * 
     * @return MAV_MISSION_RESULT indicating append success or failure reason
     * @retval MAV_MISSION_ACCEPTED Item successfully added to mission
     * @retval MAV_MISSION_INVALID Invalid waypoint parameters
     * @retval MAV_MISSION_NO_SPACE Insufficient storage capacity
     * @retval MAV_MISSION_UNSUPPORTED Unsupported waypoint command type
     * 
     * @warning Return value must be checked - failed appends leave mission incomplete
     * @warning Invalid waypoint parameters could cause navigation safety issues
     */
    MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t &) override WARN_IF_UNUSED;

    /**
     * @brief Retrieve waypoint item for ground control station download
     * 
     * @details Supports GCS mission download operations by retrieving a specific
     *          waypoint item from vehicle storage. The method looks up the waypoint
     *          by sequence number and formats it as a MAVLink MISSION_ITEM_INT
     *          message for transmission to the requesting ground control station.
     *          
     *          This enables GCS software to download and display the vehicle's
     *          current mission for verification, editing, or backup purposes.
     * 
     * @param[in]  seq Waypoint sequence number (0-based index)
     * @param[out] ret_packet MAVLink mission item packet populated with waypoint data
     * 
     * @return MAV_MISSION_RESULT indicating retrieval success or failure reason
     * @retval MAV_MISSION_ACCEPTED Item successfully retrieved and formatted
     * @retval MAV_MISSION_INVALID Invalid sequence number
     * @retval MAV_MISSION_ERROR Storage access error
     * 
     * @note Sequence numbers are 0-based and must be < item_count()
     * @warning Return value must be checked - invalid retrievals indicate storage issues
     */
    MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override WARN_IF_UNUSED;

    /**
     * @brief Get the number of waypoint items currently stored
     * 
     * @details Returns the count of waypoint mission items currently stored in
     *          the vehicle's mission system. This count is used by the MAVLink
     *          protocol for mission upload/download operations and by ground
     *          control stations to determine mission size.
     * 
     * @return Number of stored waypoint items (0 if mission is empty)
     * 
     * @note Count includes all waypoint types but excludes rally points and geofence
     */
    uint16_t item_count() const override;

    /**
     * @brief Get the maximum number of waypoint items that can be stored
     * 
     * @details Returns the storage capacity limit for waypoint mission items on
     *          this vehicle. The maximum is determined by available EEPROM/flash
     *          storage and system memory constraints. Ground control stations use
     *          this value to prevent uploading missions that exceed storage capacity.
     *          
     *          The actual maximum may vary based on waypoint complexity and
     *          available system resources.
     * 
     * @return Maximum number of waypoint items that can be stored
     * 
     * @note This limit is enforced during mission upload to prevent storage overflow
     * @warning Attempting to exceed this limit will result in mission upload failure
     */
    uint16_t max_items() const override;

    /**
     * @brief Replace existing waypoint item in stored mission
     * 
     * @details Updates an existing waypoint item in the mission storage with new
     *          data from a ground control station. This supports mission editing
     *          operations where individual waypoints are modified without requiring
     *          a complete mission re-upload. The method validates the replacement
     *          waypoint and updates the mission if parameters are valid.
     *          
     *          Mission continuity and navigation safety are maintained by validating
     *          the replacement waypoint against system limits and neighboring waypoints.
     * 
     * @param[in] mission_item_int New waypoint data with integer coordinates
     * 
     * @return MAV_MISSION_RESULT indicating replacement success or failure reason
     * @retval MAV_MISSION_ACCEPTED Item successfully replaced in mission
     * @retval MAV_MISSION_INVALID Invalid waypoint parameters or sequence number
     * @retval MAV_MISSION_ERROR Storage access error during replacement
     * @retval MAV_MISSION_UNSUPPORTED Unsupported waypoint command type
     * 
     * @note The sequence number in the mission item determines which waypoint to replace
     * @warning Return value must be checked - failed replacements leave mission inconsistent
     * @warning Replacing waypoints in an active mission may affect ongoing navigation
     */
    MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t &) override WARN_IF_UNUSED;

};

