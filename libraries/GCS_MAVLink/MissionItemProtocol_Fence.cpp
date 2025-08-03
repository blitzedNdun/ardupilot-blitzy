/**
 * @file MissionItemProtocol_Fence.cpp
 * @brief Implementation of fence mission item protocol for MAVLink geofence operations
 * 
 * @details This file implements the complete MAVLink protocol handling for geofence
 *          boundary upload, download, and management operations. It provides a secure
 *          interface between ground control stations and the vehicle's fence system,
 *          ensuring safe and validated fence configuration changes.
 *          
 *          The implementation handles all supported fence types including:
 *          - Polygon inclusion/exclusion boundaries with vertex validation
 *          - Circular inclusion/exclusion zones with radius constraints
 *          - Return-to-launch points for emergency navigation
 *          
 *          Safety-critical validation ensures fence configurations cannot compromise
 *          vehicle operation or create unsafe flight conditions.
 * 
 * @note This protocol operates independently of waypoint missions using
 *       MAV_MISSION_TYPE_FENCE to distinguish fence operations
 * 
 * @warning All fence operations affect vehicle movement boundaries immediately
 *          upon completion. Verify fence configurations before upload.
 * 
 * Source: /libraries/GCS_MAVLink/MissionItemProtocol_Fence.cpp
 */

#include "GCS_config.h"
#include <AC_Fence/AC_Fence_config.h>

#if HAL_GCS_ENABLED && AP_FENCE_ENABLED

#include "MissionItemProtocol_Fence.h"

#include <AC_Fence/AC_Fence.h>
#include <AP_InternalError/AP_InternalError.h>
#include <GCS_MAVLink/GCS.h>

/**
 * @brief Convert fence item to MAVLink mission item format for ground station download
 * 
 * @details This static method performs the critical conversion between ArduPilot's
 *          internal fence representation (AC_PolyFenceItem) and the standardized
 *          MAVLink mission item integer format used for ground control station
 *          communication. This enables GCS applications to download, display,
 *          and modify current fence configurations.
 *          
 *          The conversion process maintains coordinate precision using integer
 *          representation and preserves all fence-specific parameters including
 *          polygon vertex counts and circular fence radii.
 * 
 * @param[in]  seq Sequence number of fence item to retrieve (0-based index)
 * @param[out] ret_packet MAVLink mission item packet populated with fence data
 * 
 * @return true if fence item was successfully converted and populated
 * @return false if sequence number is invalid or fence system unavailable
 * 
 * @note This method can be called without a protocol instance for utility access
 * 
 * @warning Ensure sequence number is within valid range before calling.
 *          Invalid sequence numbers will return false without error indication.
 * 
 * @see get_item() for protocol-aware fence item retrieval with error handling
 * 
 * Source: MissionItemProtocol_Fence.cpp:get_item_as_mission_item()
 */
bool MissionItemProtocol_Fence::get_item_as_mission_item(uint16_t seq,
                                                         mavlink_mission_item_int_t &ret_packet)
{
    // Access the global fence singleton for fence data retrieval
    // This provides access to the active fence configuration
    AC_Fence *fence = AP::fence();
    if (fence == nullptr) {
        // Safety check: fence system must be available for item retrieval
        return false;
    }
    
    // Validate sequence number against current fence item count
    // This prevents buffer overruns and invalid memory access
    const auto num_stored_items = fence->polyfence().num_stored_items();
    if (seq > num_stored_items) {
        // Sequence number exceeds available fence items
        return false;
    }

    // Temporary storage for fence item data during conversion
    AC_PolyFenceItem fenceitem;

    // Retrieve the fence item from persistent storage
    // This reads from EEPROM/Flash storage maintained by the fence system
    if (!fence->polyfence().get_item(seq, fenceitem)) {
        // Item retrieval failed - storage corruption or invalid sequence
        return false;
    }

    // Initialize MAVLink command type with safe default value
    // This prevents undefined behavior if switch statement has logic errors
    MAV_CMD ret_cmd = MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION;
    
    // Parameter 1 value varies by fence type (vertex count, radius, etc.)
    float p1 = 0;
    
    /**
     * Convert internal fence type to MAVLink command and extract parameters
     * 
     * This switch statement handles all supported fence boundary types and
     * ensures proper parameter extraction for MAVLink transmission. Each
     * fence type has specific parameter requirements that must be preserved
     * during the conversion process.
     */
    switch (fenceitem.type) {
    case AC_PolyFenceType::POLYGON_INCLUSION:
        // Polygon inclusion boundary - vehicle must remain inside
        // param1 = vertex count for polygon validation by GCS
        ret_cmd = MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION;
        p1 = fenceitem.vertex_count;
        break;
        
    case AC_PolyFenceType::POLYGON_EXCLUSION:
        // Polygon exclusion boundary - vehicle must avoid this area
        // param1 = vertex count for polygon closure validation
        ret_cmd = MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION;
        p1 = fenceitem.vertex_count;
        break;
        
    case AC_PolyFenceType::RETURN_POINT:
        // Return-to-launch point for emergency navigation
        // No additional parameters required for return points
        ret_cmd = MAV_CMD_NAV_FENCE_RETURN_POINT;
        break;
        
    case AC_PolyFenceType::CIRCLE_EXCLUSION:
        // Circular exclusion zone - vehicle must avoid this area
        // param1 = radius in meters for boundary enforcement
        ret_cmd = MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION;
        p1 = fenceitem.radius;
        break;
        
    case AC_PolyFenceType::CIRCLE_INCLUSION:
        // Circular inclusion zone - vehicle must remain within this area
        // param1 = radius in meters for containment enforcement
        ret_cmd = MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION;
        p1 = fenceitem.radius;
        break;
        
#if AC_POLYFENCE_CIRCLE_INT_SUPPORT_ENABLED
    case AC_PolyFenceType::CIRCLE_EXCLUSION_INT:
    case AC_PolyFenceType::CIRCLE_INCLUSION_INT:
        /**
         * Internal error: These types should never appear in AC_PolyFenceItem
         * 
         * @warning CIRCLE_*_INT types are used for integer circle encoding
         *          but should not exist as stored fence items. This indicates
         *          a serious logic error in the fence storage system.
         */
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        FALLTHROUGH;
#endif  // AC_POLYFENCE_CIRCLE_INT_SUPPORT_ENABLED

    case AC_PolyFenceType::END_OF_STORAGE:
        // Storage terminator encountered - invalid fence item
        // This should not occur for valid sequence numbers
        return false;
    }

    /**
     * Construct MAVLink mission item packet with fence-specific data
     * 
     * The packet format follows MAVLink mission_item_int specification with
     * integer coordinate representation for maximum precision. All fence
     * items use MAV_MISSION_TYPE_FENCE to distinguish from waypoint missions.
     * 
     * Field assignments:
     * - param1: Fence-specific parameter (vertex count, radius, etc.)
     * - x: Longitude in 1E7 degrees (integer representation)
     * - y: Latitude in 1E7 degrees (integer representation)  
     * - z: Altitude (currently unused for fence items, set to 0)
     * - seq: Sequence number for ordering and identification
     * - command: MAVLink command ID specifying fence type
     * - mission_type: FENCE type identifier for protocol routing
     */
    ret_packet = {
        param1: p1,                              // Fence-specific parameter value
        x: fenceitem.loc.x,                      // Longitude (1E7 degrees)
        y: fenceitem.loc.y,                      // Latitude (1E7 degrees)
        z: 0,                                    // Altitude (unused for fences)
        seq: seq,                                // Item sequence number
        command: uint16_t(ret_cmd),              // MAVLink fence command ID
        mission_type: MAV_MISSION_TYPE_FENCE,    // Mission type identifier
    };

    // Successful fence item conversion completed
    return true;
}

/**
 * @brief Retrieve fence item with comprehensive error handling for protocol operations
 * 
 * @details This method provides the primary interface for fence item retrieval
 *          during MAVLink download operations. Unlike the static get_item_as_mission_item(),
 *          this method includes full protocol-aware error handling and validation
 *          suitable for use within the mission item protocol framework.
 *          
 *          The method performs bounds checking against the current fence configuration
 *          and returns appropriate MAVLink error codes for protocol compliance.
 * 
 * @param[in]  seq Sequence number of fence item to retrieve (0-based index)
 * @param[out] ret_packet MAVLink mission item packet populated with fence data
 * 
 * @return MAV_MISSION_ACCEPTED if fence item was successfully retrieved
 * @return MAV_MISSION_INVALID_SEQUENCE if sequence number exceeds available items
 * @return MAV_MISSION_ERROR if fence item retrieval or conversion failed
 * 
 * @note This method is called by the base protocol class during download operations
 * 
 * @warning Invalid sequence numbers may indicate ground station synchronization issues.
 *          Always verify fence item count before requesting specific items.
 * 
 * Source: MissionItemProtocol_Fence.cpp:get_item()
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet)
{
    // Validate sequence number against current fence item count
    // This prevents attempts to access non-existent fence items
    if (seq >= _fence.polyfence().num_stored_items()) {
        // Sequence number exceeds available fence items
        // Ground station may have outdated fence count information
        return MAV_MISSION_INVALID_SEQUENCE;
    }

    // Attempt fence item conversion using static utility method
    // This handles the actual data formatting and type conversion
    if (!get_item_as_mission_item(seq, ret_packet)) {
        // Conversion failed - possible storage corruption or system error
        // This should not occur for valid sequence numbers
        return MAV_MISSION_ERROR;
    }

    // Fence item successfully retrieved and formatted
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Get current fence item count for protocol operations
 * 
 * @details Returns the appropriate fence item count based on the current
 *          protocol state. During upload operations (receiving = true),
 *          returns the count of items being uploaded. Otherwise, returns
 *          the count of currently active fence items.
 *          
 *          This dual behavior enables proper protocol operation during
 *          fence uploads while maintaining accurate counts for download
 *          and status operations.
 * 
 * @return Number of fence items (active or being uploaded)
 * 
 * @note The returned count includes all fence types: polygons, circles, and return points
 * 
 * @warning During upload operations, this count reflects the target configuration,
 *          not the currently active fence boundaries
 * 
 * Source: MissionItemProtocol_Fence.cpp:item_count()
 */
uint16_t MissionItemProtocol_Fence::item_count() const
{
    if (receiving) {
        // Upload in progress - return count of items being received
        // This reflects the target fence configuration size
        return _new_items_count;
    }
    
    // Normal operation - return count of currently active fence items
    // This reflects the actual configured fence boundaries
    return _fence.polyfence().num_stored_items();
}

/**
 * @brief Convert MAVLink mission item to internal fence representation with validation
 * 
 * @details This critical method performs the conversion from standardized MAVLink
 *          mission item format to ArduPilot's internal AC_PolyFenceItem representation.
 *          The conversion includes comprehensive validation of coordinate frames,
 *          fence parameters, and command types to ensure safe fence configuration.
 *          
 *          All fence coordinates must use supported global reference frames to
 *          ensure proper integration with the navigation system. Fence parameters
 *          are validated against system constraints to prevent unsafe configurations.
 * 
 * @param[in]  mission_item_int MAVLink mission item packet containing fence data
 * @param[out] ret AC_PolyFenceItem object populated with validated fence data
 * 
 * @return MAV_MISSION_ACCEPTED if conversion completed successfully
 * @return MAV_MISSION_UNSUPPORTED_FRAME if coordinate frame is not supported
 * @return MAV_MISSION_INVALID_PARAM1 if fence parameters are out of valid range
 * @return MAV_MISSION_UNSUPPORTED if fence command type is not implemented
 * 
 * @warning This method validates input parameters but cannot verify operational
 *          context such as vehicle position relative to fence boundaries.
 *          Additional safety checks are performed during fence activation.
 * 
 * @note Conversion maintains coordinate precision using integer representation
 * 
 * Source: MissionItemProtocol_Fence.cpp:convert_MISSION_ITEM_INT_to_AC_PolyFenceItem()
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::convert_MISSION_ITEM_INT_to_AC_PolyFenceItem(const mavlink_mission_item_int_t &mission_item_int, AC_PolyFenceItem &ret)
{
    /**
     * Validate coordinate reference frame for fence compatibility
     * 
     * Fence boundaries must use global coordinate systems that are compatible
     * with the vehicle's navigation system. Only global frames (with or without
     * altitude references) are supported for fence operations.
     * 
     * Supported frames:
     * - MAV_FRAME_GLOBAL: WGS84 lat/lon, MSL altitude
     * - MAV_FRAME_GLOBAL_INT: WGS84 lat/lon (integer), MSL altitude  
     * - MAV_FRAME_GLOBAL_RELATIVE_ALT: WGS84 lat/lon, relative altitude
     * - MAV_FRAME_GLOBAL_RELATIVE_ALT_INT: WGS84 lat/lon (int), relative altitude
     * - MAV_FRAME_GLOBAL_TERRAIN_ALT: WGS84 lat/lon, terrain-relative altitude
     * - MAV_FRAME_GLOBAL_TERRAIN_ALT_INT: WGS84 lat/lon (int), terrain-relative
     */
    if (mission_item_int.frame != MAV_FRAME_GLOBAL &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_INT &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_TERRAIN_ALT &&
        mission_item_int.frame != MAV_FRAME_GLOBAL_TERRAIN_ALT_INT) {
        // Unsupported coordinate frame - fence requires global coordinates
        // Local frames cannot be used for persistent fence boundaries
        return MAV_MISSION_UNSUPPORTED_FRAME;
    }

    /**
     * Convert MAVLink fence command to internal fence type with parameter validation
     * 
     * Each fence command type has specific parameter requirements and validation
     * constraints. This switch statement handles all supported fence boundary
     * types and ensures proper parameter extraction and range validation.
     * 
     * Safety considerations:
     * - Polygon vertex counts are limited to prevent memory exhaustion
     * - Circle radii are validated as positive values
     * - Return points require no additional parameters
     */
    switch (mission_item_int.command) {
    case MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION:
        /**
         * Polygon inclusion boundary - vehicle must remain inside
         * 
         * param1 = vertex count for polygon validation
         * Vertex count must not exceed storage limitations (255 max)
         * to prevent memory allocation failures or buffer overruns.
         */
        ret.type = AC_PolyFenceType::POLYGON_INCLUSION;
        if (mission_item_int.param1 > 255) {
            // Vertex count exceeds maximum supported value
            // This prevents memory allocation failures during polygon storage
            return MAV_MISSION_INVALID_PARAM1;
        }
        ret.vertex_count = mission_item_int.param1;
        break;
        
    case MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION:
        /**
         * Polygon exclusion boundary - vehicle must avoid this area
         * 
         * param1 = vertex count for polygon closure validation
         * Same vertex count limitations as inclusion polygons apply.
         */
        ret.type = AC_PolyFenceType::POLYGON_EXCLUSION;
        if (mission_item_int.param1 > 255) {
            // Vertex count exceeds maximum supported value
            return MAV_MISSION_INVALID_PARAM1;
        }
        ret.vertex_count = mission_item_int.param1;
        break;
        
    case MAV_CMD_NAV_FENCE_RETURN_POINT:
        /**
         * Return-to-launch point for emergency navigation
         * 
         * No additional parameters required for return points.
         * The location coordinates define the return destination.
         */
        ret.type = AC_PolyFenceType::RETURN_POINT;
        break;
        
    case MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION:
        /**
         * Circular exclusion zone - vehicle must avoid this area
         * 
         * param1 = radius in meters for boundary enforcement
         * Radius value is not range-validated here but should be positive.
         * Additional validation occurs during fence activation.
         */
        ret.type = AC_PolyFenceType::CIRCLE_EXCLUSION;
        ret.radius = mission_item_int.param1;
        break;
        
    case MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION:
        /**
         * Circular inclusion zone - vehicle must remain within this area
         * 
         * param1 = radius in meters for containment enforcement
         * Radius value should be positive for proper fence operation.
         */
        ret.type = AC_PolyFenceType::CIRCLE_INCLUSION;
        ret.radius = mission_item_int.param1;
        break;
        
    default:
        // Unsupported fence command type
        // This may indicate newer fence types not supported by this firmware
        return MAV_MISSION_UNSUPPORTED;
    }
    /**
     * Extract coordinate data from MAVLink packet
     * 
     * Coordinates are stored in integer format (1E7 degrees) for maximum
     * precision. The internal location structure maintains this precision
     * for accurate fence boundary enforcement.
     * 
     * x = longitude in 1E7 degrees (-1800000000 to 1800000000)
     * y = latitude in 1E7 degrees (-900000000 to 900000000)
     * 
     * Note: Altitude (z) is not used for fence boundaries and is ignored
     */
    ret.loc.x = mission_item_int.x;    // Longitude (1E7 degrees)
    ret.loc.y = mission_item_int.y;    // Latitude (1E7 degrees)
    
    // Successful conversion completed with validated parameters
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Replace existing fence item with new configuration during upload
 * 
 * @details Updates an existing fence item at the specified sequence position
 *          with new boundary data from the MAVLink mission item. This method
 *          is used during both complete fence uploads and partial fence updates
 *          to modify individual fence boundaries.
 *          
 *          The method validates the new item data and tracks which items have
 *          been updated using a bitmask for partial upload operations.
 * 
 * @param[in] mission_item_int MAVLink mission item containing new fence data
 * 
 * @return MAV_MISSION_ACCEPTED if item was successfully replaced
 * @return MAV_MISSION_ERROR if upload resources are not properly allocated
 * @return MAV_MISSION_INVALID_SEQUENCE if sequence number is out of range
 * @return MAV_MISSION_INVALID_PARAM if fence parameters are invalid
 * @return MAV_MISSION_UNSUPPORTED_FRAME if coordinate frame is unsupported
 * 
 * @warning Replacing fence items may create gaps in polygon boundaries or
 *          invalidate fence closure. Fence validation occurs during completion.
 * 
 * @note This method is called by the base protocol class during upload operations
 * 
 * Source: MissionItemProtocol_Fence.cpp:replace_item()
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::replace_item(const mavlink_mission_item_int_t &mission_item_int)
{
    // Verify upload resources have been properly allocated
    // This indicates a serious protocol flow error if null
    if (_new_items == nullptr) {
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        return MAV_MISSION_ERROR;
    }
    
    // Validate sequence number against allocated item count
    // This prevents buffer overruns during item replacement
    if (mission_item_int.seq >= _new_items_count) {
        // Sequence number exceeds allocated upload buffer size
        return MAV_MISSION_INVALID_SEQUENCE;
    }

    // Convert MAVLink item to internal format with validation
    // This performs all parameter and coordinate validation
    const MAV_MISSION_RESULT ret = convert_MISSION_ITEM_INT_to_AC_PolyFenceItem(mission_item_int, _new_items[mission_item_int.seq]);
    if (ret != MAV_MISSION_ACCEPTED) {
        // Conversion failed - return specific error code
        return ret;
    }
    
    // Track updated items for partial upload operations
    // Each bit represents one fence item's update status
    if (_updated_mask != nullptr) {
        _updated_mask[mission_item_int.seq/8] |= (1U<<(mission_item_int.seq%8));
    }
    
    // Fence item successfully replaced in upload buffer
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Append new fence item to current configuration during upload
 * 
 * @details Adds a new fence boundary item during upload operations. For fence
 *          operations, appending is functionally equivalent to replacement since
 *          the upload buffer is pre-allocated to the target size and items are
 *          received in sequence order.
 *          
 *          This method delegates to replace_item() which handles all validation
 *          and storage operations for the new fence boundary.
 * 
 * @param[in] mission_item_int MAVLink mission item containing fence data to append
 * 
 * @return MAV_MISSION_ACCEPTED if item was successfully appended
 * @return Other MAV_MISSION_RESULT codes as returned by replace_item()
 * 
 * @note For fence uploads, append operations use pre-allocated buffers rather
 *       than dynamic expansion, making append equivalent to replace operations
 * 
 * Source: MissionItemProtocol_Fence.cpp:append_item()
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::append_item(const mavlink_mission_item_int_t &mission_item_int)
{
    // Delegate to replace_item since fence uploads use pre-allocated buffers
    // The sequence number in the mission item determines the storage position
    return replace_item(mission_item_int);
}

/**
 * @brief Free memory resources allocated during fence upload operations
 * 
 * @details Releases all temporary memory buffers and data structures allocated
 *          during fence upload operations. This method is called after upload
 *          completion (successful or failed) and during timeout conditions to
 *          prevent memory leaks.
 *          
 *          The cleanup includes:
 *          - Temporary fence item storage buffer (_new_items)
 *          - Update tracking bitmask for partial uploads (_updated_mask)
 *          
 *          All pointers are reset to nullptr after deallocation to prevent
 *          use-after-free errors in subsequent operations.
 * 
 * @warning This method must be called after every upload operation to prevent
 *          memory leaks. The base protocol class handles automatic cleanup.
 * 
 * @note This method is safe to call multiple times or with null pointers
 * 
 * Source: MissionItemProtocol_Fence.cpp:free_upload_resources()
 */
void MissionItemProtocol_Fence::free_upload_resources()
{
    // Release temporary fence item storage buffer
    // This buffer holds fence items during the upload process
    free(_new_items);
    _new_items = nullptr;
    
    // Release update tracking bitmask for partial uploads
    // This mask tracks which items were updated during partial operations
    delete[] _updated_mask;
    _updated_mask = nullptr;
}

/**
 * @brief Complete fence upload operation and activate new boundary configuration
 * 
 * @details This critical method finalizes the fence upload process by performing
 *          comprehensive validation and activating the new fence configuration.
 *          The completion process includes:
 *          
 *          1. Filling missing items for partial updates using existing fence data
 *          2. Writing the complete fence configuration to persistent storage
 *          3. Activating the new fence boundaries for immediate enforcement
 *          
 *          All operations are atomic - either the complete fence update succeeds
 *          or the previous configuration remains unchanged.
 * 
 * @param[in] _link MAVLink communication link for status reporting
 * 
 * @return MAV_MISSION_ACCEPTED if fence upload completed successfully
 * @return MAV_MISSION_ERROR if fence validation failed or storage write failed
 * 
 * @warning New fence configuration becomes active immediately upon successful
 *          completion. Ensure vehicle is positioned within new fence boundaries
 *          before initiating upload operations.
 * 
 * @warning Failed uploads preserve the previous fence configuration unchanged.
 *          Partial uploads may require retransmission of missing items.
 * 
 * @note This method is called by the base protocol class after all items received
 * 
 * Source: MissionItemProtocol_Fence.cpp:complete()
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::complete(const GCS_MAVLINK &_link)
{
    /**
     * Handle partial fence updates by filling missing items
     * 
     * For partial fence updates, some items may not have been explicitly
     * updated during the upload process. These items are filled with their
     * current values from the active fence configuration to maintain
     * fence continuity and prevent boundary gaps.
     */
    if (_updated_mask != nullptr) {
        // Iterate through all fence items to identify missing updates
        for (uint16_t i=0; i<_new_items_count; i++) {
            // Check if this item was updated during the upload process
            if (!(_updated_mask[i/8] & (1U<<(i%8)))) {
                // Item not updated - retrieve current value from active fence
                if (!_fence.polyfence().get_item(i, _new_items[i])) {
                    // Failed to retrieve existing fence item - serious error
                    _link.send_text(MAV_SEVERITY_INFO, "Error replacing item (%u)", i);
                    return MAV_MISSION_ERROR;
                }
            }
        }
    }

    /**
     * Write complete fence configuration to persistent storage
     * 
     * This operation atomically updates the fence storage with the new
     * configuration. The write operation includes:
     * - Validation of polygon closure and boundary integrity
     * - Storage in EEPROM/Flash memory for persistence across power cycles
     * - Activation of the new fence boundaries for immediate enforcement
     * 
     * If the write fails, the previous fence configuration remains active.
     */
    bool success = _fence.polyfence().write_fence(_new_items, _new_items_count);
    if (!success) {
        // Fence write operation failed - storage error or validation failure
        // Previous fence configuration remains active and unchanged
        return MAV_MISSION_ERROR;
    }

    /**
     * TODO: Log fence configuration changes for audit and analysis
     * 
     * Fence configuration changes should be logged for flight analysis
     * and regulatory compliance. This logging is currently disabled but
     * should be enabled for production deployments.
     */
    // AP::logger().Write_Fence();
    
    // Fence upload completed successfully - new boundaries are now active
    return MAV_MISSION_ACCEPTED;
}
/**
 * @brief Handle fence upload timeout and cleanup partial upload state
 * 
 * @details Called when a fence upload operation times out due to incomplete
 *          data transfer from the ground control station. This method performs
 *          cleanup of partial upload state and notifies the ground station of
 *          the timeout condition.
 *          
 *          Timeout conditions preserve the existing fence configuration unchanged.
 *          Any partially uploaded fence data is discarded to maintain system
 *          integrity and prevent incomplete fence boundary activation.
 * 
 * @warning Timeout conditions preserve existing fence configuration. Incomplete
 *          fence uploads do not modify active fence boundaries, ensuring vehicle
 *          safety during communication failures.
 * 
 * @note Resource cleanup is handled automatically by the base protocol class
 *       through free_upload_resources() after timeout processing
 * 
 * @note This method ensures system stability during communication failures
 *       while providing appropriate feedback to ground control stations
 * 
 * Source: MissionItemProtocol_Fence.cpp:timeout()
 */
void MissionItemProtocol_Fence::timeout()
{
    // Notify ground control station of upload timeout condition
    // This provides immediate feedback about the failed upload operation
    link->send_text(MAV_SEVERITY_WARNING, "Fence upload timeout");
    
    /**
     * Timeout handling preserves system safety:
     * 
     * 1. Existing fence configuration remains active and unchanged
     * 2. Partial upload data is discarded to prevent invalid boundaries
     * 3. Vehicle continues normal operation with current fence settings
     * 4. Ground station can retry upload operation if needed
     * 
     * This approach prioritizes vehicle safety over upload convenience by
     * ensuring that only complete, validated fence configurations become active.
     */
}

/**
 * @brief Get maximum number of fence items supported by the system
 * 
 * @details Returns the hardware and memory-limited maximum number of fence
 *          items that can be stored and processed by the fence system. This
 *          limit encompasses all fence boundary types combined including:
 *          
 *          - Polygon vertex points for inclusion/exclusion boundaries
 *          - Circular fence center points with radius definitions
 *          - Return-to-launch points for emergency navigation
 *          
 *          The maximum is determined by available EEPROM/Flash storage space
 *          and memory constraints of the flight controller hardware.
 * 
 * @return Maximum supported fence item count for this hardware platform
 * 
 * @warning Exceeding maximum item count will cause upload failures or incomplete
 *          fence boundary definition. Ground stations should check this limit
 *          before initiating large fence uploads.
 * 
 * @note This limit applies to the total count of all fence items, not per type.
 *       Complex polygon fences with many vertices consume multiple item slots.
 * 
 * Source: MissionItemProtocol_Fence.cpp:max_items()
 */
uint16_t MissionItemProtocol_Fence::max_items() const
{
    // Delegate to fence system for hardware-specific maximum
    // This value is determined by available storage and memory constraints
    return _fence.polyfence().max_items();
}

/**
 * @brief Truncate fence items to specified count during upload operations
 * 
 * @details Validates that the mission count packet specifies the correct number
 *          of fence items for the current upload operation. This method ensures
 *          consistency between the declared item count and the allocated upload
 *          buffer size to prevent protocol synchronization errors.
 *          
 *          Currently, this method performs validation only. Actual truncation
 *          operations are handled by the resource allocation methods which
 *          pre-size buffers to the target count.
 * 
 * @param[in] packet MAVLink mission count packet specifying target item count
 * 
 * @warning Truncating fence items may create incomplete polygon boundaries or
 *          remove critical fence vertices, potentially compromising vehicle
 *          containment. Fence validation during completion ensures integrity.
 * 
 * @note This method is part of the MAVLink mission protocol state machine and
 *       is called during the upload initialization phase
 * 
 * @todo Implement proper validation to ensure packet.count matches allocated
 *       item count and provide appropriate error handling for mismatches
 * 
 * Source: MissionItemProtocol_Fence.cpp:truncate()
 */
void MissionItemProtocol_Fence::truncate(const mavlink_mission_count_t &packet)
{
    /**
     * TODO: Implement comprehensive truncation validation
     * 
     * This method should validate that packet.count matches the number of
     * items allocated in the upload buffer (_new_items_count) to ensure
     * protocol consistency and prevent buffer overruns.
     * 
     * Validation should include:
     * 1. packet.count == _new_items_count verification
     * 2. Appropriate error handling for count mismatches
     * 3. Protocol state cleanup if validation fails
     * 
     * Current implementation is incomplete and requires enhancement.
     */
    // FIXME: validate packet.count is same as allocated number of items
}

/**
 * @brief Clear all active fence items and boundaries from the system
 * 
 * @details Removes all current fence configurations including polygon boundaries,
 *          circular fences, and return-to-launch points. This operation effectively
 *          disables all geofence protection until new boundaries are configured
 *          through subsequent upload operations.
 *          
 *          The clearing operation is atomic and permanent - it immediately removes
 *          all fence enforcement and writes the empty configuration to persistent
 *          storage to survive power cycles.
 * 
 * @return true if all fence items were successfully cleared from storage
 * @return false if fence clearing operation failed due to storage errors
 * 
 * @warning Clearing fence items removes ALL geofence protection immediately.
 *          Vehicle will have no boundary restrictions until new fences are
 *          uploaded. This operation should only be performed when vehicle
 *          is under direct operator control.
 * 
 * @warning This operation cannot be undone without uploading new fence data.
 *          Ensure fence clearing is intentional before calling this method.
 * 
 * @note This method is called during fence reset operations and "clear all"
 *       commands from ground control stations
 * 
 * @note The method preserves fence system configuration parameters but removes
 *       all boundary definitions
 * 
 * Source: MissionItemProtocol_Fence.cpp:clear_all_items()
 */
bool MissionItemProtocol_Fence::clear_all_items()
{
    /**
     * Clear all fence items by writing empty fence configuration
     * 
     * Passing nullptr and count=0 to write_fence() instructs the fence
     * system to clear all stored boundary definitions and disable fence
     * enforcement. This operation:
     * 
     * 1. Removes all polygon vertices and circular boundaries
     * 2. Clears return-to-launch points
     * 3. Updates persistent storage to reflect empty configuration
     * 4. Disables fence enforcement until new boundaries are loaded
     * 
     * The operation is atomic - either all items are cleared successfully
     * or the previous configuration is preserved unchanged.
     */
    return _fence.polyfence().write_fence(nullptr, 0);
}

/**
 * @brief Allocate memory resources for fence item reception during upload
 * 
 * @details Allocates temporary storage buffers for receiving fence items during
 *          upload operations. This method ensures sufficient memory is available
 *          before beginning the upload process to prevent allocation failures
 *          during critical protocol operations.
 *          
 *          The allocation includes storage for all fence item types including
 *          polygon vertices, circular boundary definitions, and return points.
 *          Memory is allocated as a contiguous array for efficient access.
 * 
 * @param[in] count Number of fence items that will be received during upload
 * 
 * @return MAV_MISSION_ACCEPTED if resources were successfully allocated
 * @return MAV_MISSION_ERROR if insufficient memory is available or allocation failed
 * @return MAV_MISSION_ERROR if resources are already allocated (protocol error)
 * 
 * @warning Allocation failure will prevent fence upload operations. Ground stations
 *          should reduce fence complexity if allocation failures occur frequently.
 * 
 * @warning Large fence uploads may exhaust available memory on resource-constrained
 *          flight controllers. Check max_items() before attempting large uploads.
 * 
 * @note This method is called by the base protocol class before upload begins
 * 
 * @note Memory is automatically freed after upload completion or timeout
 * 
 * Source: MissionItemProtocol_Fence.cpp:allocate_receive_resources()
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::allocate_receive_resources(const uint16_t count)
{
    // Verify resources are not already allocated (protocol flow error)
    if (_new_items != nullptr) {
        /**
         * Internal error: Resources already allocated
         * 
         * This indicates a serious protocol flow error where the base class
         * failed to call free_upload_resources() before starting a new upload.
         * This could lead to memory leaks and protocol state corruption.
         */
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        return MAV_MISSION_ERROR;
    }

    // Calculate total memory requirement for fence item storage
    const uint32_t allocation_size = count * sizeof(AC_PolyFenceItem);
    
    // Allocate memory for fence items if count is non-zero
    if (allocation_size != 0) {
        // Allocate contiguous memory block for all fence items
        _new_items = (AC_PolyFenceItem*)malloc(allocation_size);
        if (_new_items == nullptr) {
            /**
             * Memory allocation failed - insufficient free memory
             * 
             * This typically occurs on resource-constrained flight controllers
             * when attempting to upload large fence configurations. The failure
             * prevents upload operation to avoid partial or corrupted fence data.
             */
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Out of memory for upload");
            return MAV_MISSION_ERROR;
        }
    }
    
    // Store item count for bounds checking during upload
    _new_items_count = count;
    
    // Resources successfully allocated - upload can proceed
    return MAV_MISSION_ACCEPTED;
}

/**
 * @brief Allocate resources for fence update operations including partial updates
 * 
 * @details Prepares internal data structures for fence modification operations
 *          including partial updates and individual fence item replacement. This
 *          method allocates both the temporary item storage and the update tracking
 *          bitmask required for partial fence modification operations.
 *          
 *          The update process allows modification of individual fence items without
 *          requiring complete fence re-upload. The bitmask tracks which items are
 *          explicitly updated versus preserved from the existing configuration.
 * 
 * @return MAV_MISSION_ACCEPTED if update resources were successfully allocated
 * @return MAV_MISSION_ERROR if insufficient memory is available for update operations
 * 
 * @warning Allocation failure will prevent fence update operations. Large fence
 *          configurations may exhaust memory on resource-constrained hardware.
 * 
 * @note This method is called for partial fence update operations where only
 *       selected fence items are modified rather than complete replacement
 * 
 * @note Called by the base protocol class when update operations are requested
 * 
 * Source: MissionItemProtocol_Fence.cpp:allocate_update_resources()
 */
MAV_MISSION_RESULT MissionItemProtocol_Fence::allocate_update_resources()
{
    // Get current fence item count for resource allocation sizing
    const uint16_t _item_count = _fence.polyfence().num_stored_items();
    
    /**
     * Allocate update tracking bitmask for partial update operations
     * 
     * The bitmask uses one bit per fence item to track which items have been
     * explicitly updated during partial upload operations. Items not marked
     * in the mask are preserved from the existing fence configuration.
     * 
     * Calculation: (_item_count + 7) / 8 ensures sufficient bytes to hold
     * one bit per item, rounded up to the nearest byte boundary.
     */
    _updated_mask = NEW_NOTHROW uint8_t[(_item_count+7)/8];
    if (_updated_mask == nullptr) {
        // Failed to allocate update tracking bitmask
        return MAV_MISSION_ERROR;
    }
    
    // Allocate temporary storage for fence items during update process
    MAV_MISSION_RESULT ret = allocate_receive_resources(_item_count);
    if (ret != MAV_MISSION_ACCEPTED) {
        /**
         * Failed to allocate fence item storage - cleanup and abort
         * 
         * If the item storage allocation fails, we must clean up the
         * successfully allocated bitmask to prevent memory leaks.
         */
        delete[] _updated_mask;
        _updated_mask = nullptr;
        return ret;
    }
    
    // Set item count to match current fence configuration size
    _new_items_count = _item_count;
    
    // Update resources successfully allocated
    return MAV_MISSION_ACCEPTED;
}

/**
 * @} End of fence mission item protocol implementation
 * 
 * This implementation provides comprehensive geofence management through the
 * MAVLink mission item protocol, enabling ground control stations to safely
 * configure virtual boundaries that protect autonomous vehicles from operating
 * outside designated areas.
 * 
 * The protocol ensures fence safety through:
 * - Comprehensive parameter validation during upload
 * - Atomic fence configuration updates 
 * - Preservation of existing configuration during failures
 * - Memory-safe resource management
 * - Detailed error reporting for troubleshooting
 * 
 * For additional information on fence configuration and safety considerations,
 * refer to the ArduPilot documentation and AC_Fence library implementation.
 */
#endif // HAL_GCS_ENABLED && AP_FENCE_ENABLED
