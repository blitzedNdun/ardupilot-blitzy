/**
 * @file MissionItemProtocol_Fence.h
 * @brief Fence mission item protocol implementation for MAVLink communication
 */

#pragma once

#include "MissionItemProtocol.h"

#include <AC_Fence/AC_Fence.h>

class AC_PolyFence_loader;

/**
 * @brief Fence-specific mission item protocol handler for MAVLink communication
 * 
 * @details This class implements the mission item protocol specifically for 
 *          geofence boundary upload and download operations via MAVLink. It provides
 *          a secure interface for ground control stations to configure virtual
 *          boundaries that restrict vehicle movement within defined areas.
 *          
 *          The protocol handles polygon fence vertices, circular fence boundaries,
 *          and altitude limits through standardized MAVLink mission item messages.
 *          All fence operations include comprehensive validation to prevent
 *          unsafe configurations that could compromise vehicle safety.
 * 
 * @note This protocol operates independently of waypoint missions and uses
 *       MAV_MISSION_TYPE_FENCE to distinguish fence items from other mission types
 * 
 * @warning Fence configuration changes take effect immediately upon upload completion.
 *          Ensure fence boundaries are appropriate for current vehicle position and
 *          operational requirements before initiating upload operations.
 * 
 * Source: /libraries/GCS_MAVLink/MissionItemProtocol_Fence.h
 */
class MissionItemProtocol_Fence : public MissionItemProtocol {
public:
    /**
     * @brief Construct a new fence mission item protocol handler
     * 
     * @details Initializes the fence protocol handler with a reference to the
     *          active fence system. This establishes the connection between
     *          MAVLink fence operations and the vehicle's geofence management.
     * 
     * @param[in] fence Reference to the AC_Fence system managing geofence boundaries
     * 
     * @note The fence reference must remain valid for the lifetime of this protocol instance
     */
    MissionItemProtocol_Fence(class AC_Fence &fence) :
        _fence(fence) {}

    /**
     * @brief Get the MAVLink mission type for fence operations
     * 
     * @details Returns the standardized MAVLink mission type identifier for
     *          fence-related mission items, enabling ground control stations
     *          to distinguish fence uploads from waypoint missions.
     * 
     * @return MAV_MISSION_TYPE_FENCE indicating fence mission item type
     * 
     * @note This override ensures fence items are processed separately from waypoints
     */
    MAV_MISSION_TYPE mission_type() const override {
        return MAV_MISSION_TYPE_FENCE;
    }

    /**
     * @brief Truncate fence items to specified count during upload
     * 
     * @details Reduces the number of active fence items to match the count
     *          specified in the MAVLink mission count packet. This operation
     *          removes excess fence vertices or boundaries that exceed the
     *          new item limit.
     * 
     * @param[in] packet MAVLink mission count packet specifying target item count
     * 
     * @warning Truncating fence items may create incomplete polygon boundaries
     *          or remove critical fence vertices, potentially compromising vehicle
     *          containment. Verify fence integrity after truncation operations.
     */
    void truncate(const mavlink_mission_count_t &packet) override;

    /**
     * @brief Complete fence upload operation and activate new boundaries
     * 
     * @details Finalizes the fence upload process by validating all received
     *          fence items, checking polygon closure, and activating the new
     *          fence configuration. This method performs comprehensive safety
     *          checks before enabling fence enforcement.
     * 
     * @param[in] _link MAVLink communication link used for the upload operation
     * 
     * @return MAV_MISSION_ACCEPTED if fence upload completed successfully
     * @return MAV_MISSION_ERROR if fence validation failed or configuration is unsafe
     * @return MAV_MISSION_UNSUPPORTED_FRAME if fence coordinates use unsupported reference frame
     * 
     * @warning New fence configuration becomes active immediately upon successful completion.
     *          Ensure vehicle is positioned within new fence boundaries before upload.
     * 
     * @note Failed uploads preserve the previous fence configuration unchanged
     */
    MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;

    /**
     * @brief Handle fence upload timeout and cleanup resources
     * 
     * @details Called when a fence upload operation times out due to incomplete
     *          data transfer from the ground control station. Performs cleanup
     *          of partially uploaded fence data and restores the previous
     *          fence configuration to maintain operational safety.
     * 
     * @warning Timeout conditions preserve existing fence configuration.
     *          Incomplete fence uploads do not modify active fence boundaries.
     * 
     * @note This method ensures system stability during communication failures
     */
    void timeout() override;

    /**
     * @brief Convert fence item to MAVLink mission item format for download
     * 
     * @details Converts an internal fence boundary item to the standardized
     *          MAVLink mission item integer format for transmission to ground
     *          control stations. This enables GCS applications to download
     *          and display current fence configurations.
     * 
     * @param[in]  seq Sequence number of the fence item to retrieve (0-based index)
     * @param[out] ret_packet MAVLink mission item packet populated with fence data
     * 
     * @return true if fence item was successfully converted and populated
     * @return false if sequence number is invalid or fence item does not exist
     * 
     * @note This static method can be called without a protocol instance
     * @warning Ensure sequence number is within valid range before calling
     * 
     * Source: MissionItemProtocol_Fence::get_item_as_mission_item()
     */
    static bool get_item_as_mission_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet);

    /**
     * @brief Convert MAVLink mission item to internal fence item representation
     * 
     * @details Converts a received MAVLink mission item integer packet into
     *          the internal AC_PolyFenceItem format used by the fence system.
     *          Performs comprehensive validation of coordinate values, fence
     *          types, and parameter constraints during conversion.
     * 
     * @param[in]  mission_item_int MAVLink mission item packet containing fence data
     * @param[out] ret AC_PolyFenceItem object populated with converted fence data
     * 
     * @return MAV_MISSION_ACCEPTED if conversion completed successfully
     * @return MAV_MISSION_INVALID_PARAM if fence parameters are out of range
     * @return MAV_MISSION_UNSUPPORTED_FRAME if coordinate frame is not supported
     * @return MAV_MISSION_UNSUPPORTED if fence command type is not implemented
     * 
     * @warning Invalid fence coordinates or parameters may compromise vehicle safety.
     *          This method validates all inputs but cannot verify operational context.
     * 
     * @note Conversion maintains precision using integer coordinate representation
     * 
     * Source: MissionItemProtocol_Fence::convert_MISSION_ITEM_INT_to_AC_PolyFenceItem()
     */
    static MAV_MISSION_RESULT convert_MISSION_ITEM_INT_to_AC_PolyFenceItem(const mavlink_mission_item_int_t &mission_item_int, class AC_PolyFenceItem &ret);

protected:

    /**
     * @brief Get the message ID for fence item requests
     * 
     * @details Returns the appropriate AP message identifier used for requesting
     *          the next fence item during upload operations. This ensures fence
     *          requests are properly queued and processed by the scheduler.
     * 
     * @return MSG_NEXT_MISSION_REQUEST_FENCE message ID for fence item requests
     * 
     * @note This override distinguishes fence requests from waypoint mission requests
     */
    ap_message next_item_ap_message_id() const override {
        return MSG_NEXT_MISSION_REQUEST_FENCE;
    }

    /**
     * @brief Clear all active fence items and boundaries
     * 
     * @details Removes all current fence configurations including polygon
     *          boundaries, circular fences, and altitude limits. This operation
     *          effectively disables geofence protection until new boundaries
     *          are configured.
     * 
     * @return true if all fence items were successfully cleared
     * @return false if fence clearing operation failed
     * 
     * @warning Clearing fence items removes all geofence protection immediately.
     *          Vehicle will have no boundary restrictions until new fences are uploaded.
     * 
     * @note This method is called during fence reset and clear all operations
     */
    bool clear_all_items() override WARN_IF_UNUSED;

private:
    /**
     * @brief Reference to the active fence management system
     * 
     * @details Maintains connection to the AC_Fence system that manages
     *          geofence boundaries, enforcement policies, and safety actions.
     *          This reference enables the protocol to interact with the
     *          vehicle's fence subsystem during upload and download operations.
     * 
     * @note This reference must remain valid throughout the protocol instance lifetime
     */
    class AC_Fence &_fence;

    /**
     * @brief Get current number of active fence items
     * 
     * @details Returns the total count of fence boundaries currently configured
     *          in the fence system, including polygon vertices, circular fences,
     *          and altitude limits.
     * 
     * @return Number of active fence items (0 if no fences configured)
     * 
     * @note Count includes all fence types and boundary definitions
     */
    uint16_t item_count() const override;

    /**
     * @brief Get maximum number of fence items supported
     * 
     * @details Returns the hardware and memory-limited maximum number of
     *          fence items that can be stored and processed by the system.
     *          This limit includes all fence boundary types combined.
     * 
     * @return Maximum supported fence item count
     * 
     * @warning Exceeding maximum item count may cause upload failures or
     *          incomplete fence boundary definition
     */
    uint16_t max_items() const override;

    /**
     * @brief Replace existing fence item with new configuration
     * 
     * @details Updates an existing fence item at the specified sequence position
     *          with new boundary data from the MAVLink mission item. Validates
     *          the new item before replacement to ensure fence integrity.
     * 
     * @param[in] mission_item_int MAVLink mission item containing new fence data
     * 
     * @return MAV_MISSION_ACCEPTED if item was successfully replaced
     * @return MAV_MISSION_INVALID_SEQUENCE if sequence number is out of range
     * @return MAV_MISSION_INVALID_PARAM if fence parameters are invalid
     * 
     * @warning Replacing fence items may create gaps in polygon boundaries
     *          or invalidate fence closure. Verify fence integrity after replacement.
     */
    MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t&) override WARN_IF_UNUSED;

    /**
     * @brief Append new fence item to current configuration
     * 
     * @details Adds a new fence boundary item to the end of the current
     *          fence configuration. Validates the new item and checks
     *          capacity constraints before appending.
     * 
     * @param[in] mission_item_int MAVLink mission item containing fence data to append
     * 
     * @return MAV_MISSION_ACCEPTED if item was successfully appended
     * @return MAV_MISSION_NO_SPACE if maximum item count would be exceeded
     * @return MAV_MISSION_INVALID_PARAM if fence parameters are invalid
     * 
     * @note Appended items are added to the end of the fence item sequence
     */
    MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t&) override WARN_IF_UNUSED;

    /**
     * @brief Retrieve fence item for download to ground control station
     * 
     * @details Retrieves a specific fence item by sequence number and formats
     *          it as a MAVLink mission item for transmission to the requesting
     *          ground control station during fence download operations.
     * 
     * @param[in]  seq Sequence number of fence item to retrieve (0-based)
     * @param[out] ret_packet MAVLink mission item packet populated with fence data
     * 
     * @return MAV_MISSION_ACCEPTED if item was successfully retrieved
     * @return MAV_MISSION_INVALID_SEQUENCE if sequence number is out of range
     * 
     * @note This method is called during fence download operations
     */
    MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override WARN_IF_UNUSED;

    /**
     * @brief Free memory resources allocated during fence upload
     * 
     * @details Releases temporary memory buffers and data structures
     *          allocated during fence upload operations. Called after
     *          upload completion or timeout to prevent memory leaks.
     * 
     * @note This method ensures proper cleanup regardless of upload success or failure
     */
    void free_upload_resources() override;

    /**
     * @brief Allocate memory resources for fence item reception
     * 
     * @details Allocates temporary storage buffers for receiving fence
     *          items during upload operations. Ensures sufficient memory
     *          is available before beginning the upload process.
     * 
     * @param[in] count Number of fence items that will be received
     * 
     * @return MAV_MISSION_ACCEPTED if resources were successfully allocated
     * @return MAV_MISSION_NO_SPACE if insufficient memory is available
     * 
     * @warning Allocation failure will prevent fence upload operations.
     *          Check available memory before initiating large fence uploads.
     */
    MAV_MISSION_RESULT allocate_receive_resources(const uint16_t count) override WARN_IF_UNUSED;

    /**
     * @brief Allocate resources for fence update operations
     * 
     * @details Prepares internal data structures for fence modification
     *          operations including partial updates and fence item replacement.
     *          Ensures system is ready for fence configuration changes.
     * 
     * @return MAV_MISSION_ACCEPTED if update resources were successfully allocated
     * @return MAV_MISSION_NO_SPACE if insufficient resources are available
     * 
     * @note Called before fence update operations to ensure system readiness
     */
    MAV_MISSION_RESULT allocate_update_resources() override WARN_IF_UNUSED;

    /**
     * @brief Temporary storage for new fence items during upload
     * 
     * @details Array of AC_PolyFenceItem objects used to store fence
     *          boundary data during upload operations before validation
     *          and activation. Released after upload completion.
     * 
     * @note Memory is allocated dynamically based on upload item count
     */
    class AC_PolyFenceItem *_new_items;

    /**
     * @brief Count of fence items in temporary storage
     * 
     * @details Number of fence items currently stored in the _new_items
     *          array during upload operations. Used for bounds checking
     *          and validation during the upload process.
     */
    uint16_t _new_items_count;

    /**
     * @brief Bitmask tracking updated fence items during partial uploads
     * 
     * @details Each bit corresponds to a fence item position and indicates
     *          whether that item has been updated during partial upload
     *          operations. Used to track upload progress and identify
     *          missing items.
     * 
     * @note Allocated dynamically based on fence item count during updates
     */
    uint8_t *_updated_mask;
};
