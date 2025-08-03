/**
 * @file MissionItemProtocol_Rally.h
 * @brief Rally point mission item protocol handler for MAVLink communication
 * 
 * This file implements the MAVLink protocol handler for rally point operations,
 * providing comprehensive interface for rally point upload, download, and management
 * through the MAVLink mission protocol.
 */

#pragma once

#include <AP_Rally/AP_Rally.h>

#if HAL_RALLY_ENABLED

#include "MissionItemProtocol.h"

/**
 * @brief Rally point mission item protocol handler
 * 
 * @details This class implements the MAVLink mission protocol specifically for
 *          managing rally points in ArduPilot autopilot systems. Rally points
 *          serve as safe return locations for autonomous vehicles when failsafe
 *          conditions are triggered or emergency landing is required.
 * 
 *          The protocol handler manages the complete lifecycle of rally point
 *          operations including:
 *          - Rally point upload from ground control stations
 *          - Rally point download to ground control stations  
 *          - Rally point validation and storage management
 *          - Rally point mission command processing and conversion
 * 
 *          Rally points are critical safety features that provide predetermined
 *          safe locations for vehicle recovery during emergency situations.
 * 
 * @note Rally points are stored persistently in EEPROM and survive power cycles
 * @warning Improper rally point configuration can result in unsafe recovery behavior
 */
class MissionItemProtocol_Rally : public MissionItemProtocol {
public:
    /**
     * @brief Construct rally point protocol handler
     * 
     * @details Initializes the rally point mission protocol handler with reference
     *          to the AP_Rally subsystem. The protocol handler acts as a bridge
     *          between MAVLink communication and the internal rally point storage
     *          and management system.
     * 
     * @param[in] _rally Reference to the AP_Rally subsystem instance
     * 
     * @note The rally reference must remain valid for the lifetime of this object
     */
    MissionItemProtocol_Rally(class AP_Rally &_rally) :
        rally(_rally) {}

    /**
     * @brief Truncate rally point list to specified count
     * 
     * @details Removes rally points beyond the specified count, effectively
     *          resizing the rally point list. This method is called during
     *          mission upload operations when the ground control station
     *          specifies fewer rally points than currently stored.
     * 
     * @param[in] packet MAVLink mission count packet containing target count
     * 
     * @warning Truncation permanently removes rally points and cannot be undone
     * @note This operation modifies persistent storage immediately
     */
    void truncate(const mavlink_mission_count_t &packet) override;

    /**
     * @brief Get the mission type identifier for rally points
     * 
     * @details Returns the MAVLink mission type constant that identifies
     *          this protocol handler as managing rally point operations.
     *          This is used by the MAVLink protocol stack to route
     *          mission-related messages to the appropriate handler.
     * 
     * @return MAV_MISSION_TYPE_RALLY indicating rally point mission type
     * 
     * @note This method is called frequently during message routing
     */
    MAV_MISSION_TYPE mission_type() const override { return MAV_MISSION_TYPE_RALLY; }

    /**
     * @brief Complete rally point mission transfer
     * 
     * @details Finalizes a rally point upload or download operation, performing
     *          final validation, committing changes to persistent storage, and
     *          notifying the ground control station of successful completion.
     *          This method ensures data consistency and handles any cleanup
     *          required after the transfer.
     * 
     * @param[in] _link Reference to the MAVLink communication link
     * 
     * @return MAV_MISSION_ACCEPTED on successful completion
     * @return MAV_MISSION_ERROR if validation or storage fails
     * @return MAV_MISSION_DENIED if rally points are disabled
     * 
     * @warning Failure during completion may leave rally points in inconsistent state
     * @note This method triggers immediate EEPROM write operations
     */
    MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;

    /**
     * @brief Handle mission transfer timeout
     * 
     * @details Called when a rally point mission transfer times out due to
     *          communication failure or ground control station unresponsiveness.
     *          Performs cleanup of partial transfers and resets the protocol
     *          handler to a consistent state.
     * 
     * @warning Timeout during upload may result in partial rally point data
     * @note Timeout duration is configurable via upload_timeout_ms parameter
     */
    void timeout() override;

    /**
     * @brief Convert rally point to MAVLink mission item format
     * 
     * @details Converts an internal ArduPilot rally point representation to
     *          the standard MAVLink mission item integer format for transmission
     *          to ground control stations. This method handles coordinate
     *          conversion, altitude reference transformation, and rally-specific
     *          parameter encoding.
     * 
     * @param[in]  seq        Rally point sequence number (0-based index)
     * @param[out] ret_packet MAVLink mission item packet to populate
     * 
     * @return true if rally point exists and conversion successful
     * @return false if sequence number invalid or rally point unavailable
     * 
     * @note Coordinates are converted to WGS84 decimal degrees with 1E7 scaling
     * @note Altitude is encoded relative to mean sea level (MSL)
     * @warning Invalid sequence numbers may return uninitialized data
     */
    static bool get_item_as_mission_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet);

    /**
     * @brief Convert MAVLink mission item to rally location
     * 
     * @details Converts a MAVLink mission item integer packet received from
     *          a ground control station into ArduPilot's internal RallyLocation
     *          representation. Performs comprehensive validation of coordinates,
     *          altitude limits, and rally-specific parameters.
     * 
     *          Validation includes:
     *          - Coordinate range checking (-90 to +90 latitude, -180 to +180 longitude)
     *          - Altitude limit validation (configurable minimum/maximum)
     *          - Command type verification (MAV_CMD_NAV_RALLY_POINT)
     *          - Parameter range validation for rally-specific settings
     * 
     * @param[in]  cmd MAVLink mission item packet containing rally point data
     * @param[out] ret ArduPilot RallyLocation object to populate
     * 
     * @return MAV_MISSION_ACCEPTED if conversion successful
     * @return MAV_MISSION_INVALID if command type incorrect
     * @return MAV_MISSION_INVALID_PARAM1 if latitude out of range
     * @return MAV_MISSION_INVALID_PARAM2 if longitude out of range
     * @return MAV_MISSION_INVALID_PARAM3 if altitude out of range
     * 
     * @warning Invalid coordinates can cause navigation failures
     * @note Altitude limits are enforced based on vehicle configuration
     */
    static MAV_MISSION_RESULT convert_MISSION_ITEM_INT_to_RallyLocation(const mavlink_mission_item_int_t &cmd, class RallyLocation &ret) WARN_IF_UNUSED;

protected:
    /**
     * @brief Get the AP message ID for next rally point request
     * 
     * @details Returns the ArduPilot internal message identifier used to
     *          schedule the next mission item request when downloading
     *          rally points from a ground control station. This message
     *          type is queued in the scheduler for transmission.
     * 
     * @return MSG_NEXT_MISSION_REQUEST_RALLY message identifier
     * 
     * @note This method is called by the base class during download operations
     */
    ap_message next_item_ap_message_id() const override {
        return MSG_NEXT_MISSION_REQUEST_RALLY;
    }

    /**
     * @brief Clear all stored rally points
     * 
     * @details Removes all rally points from persistent storage, effectively
     *          resetting the rally point system to its initial state. This
     *          operation is irreversible and immediately commits changes
     *          to EEPROM storage.
     * 
     * @return true if all rally points successfully cleared
     * @return false if storage operation failed
     * 
     * @warning This operation cannot be undone - all rally points are permanently lost
     * @note This method is called during mission clear operations
     */
    bool clear_all_items() override WARN_IF_UNUSED;

private:
    /// Reference to the AP_Rally subsystem for rally point storage and management
    AP_Rally &rally;

    /**
     * @brief Get current number of stored rally points
     * 
     * @details Returns the count of rally points currently stored in the
     *          AP_Rally subsystem. This count includes all valid rally points
     *          and is used by the mission protocol to determine transfer
     *          progress and completion status.
     * 
     * @return Number of currently stored rally points (0 to max_items())
     * 
     * @note This count reflects persistent storage state
     */
    uint16_t item_count() const override;

    /**
     * @brief Get maximum number of rally points supported
     * 
     * @details Returns the maximum number of rally points that can be stored
     *          by the system, as determined by the AP_Rally configuration and
     *          available EEPROM storage space. This limit is compile-time
     *          configurable and hardware-dependent.
     * 
     * @return Maximum rally point capacity (typically 10-50 depending on hardware)
     * 
     * @note This limit is enforced during upload operations
     * @warning Exceeding this limit will result in mission rejection
     */
    uint16_t max_items() const override;

    /**
     * @brief Replace existing rally point at specified index
     * 
     * @details Replaces an existing rally point at the specified sequence number
     *          with data from the provided MAVLink mission item. Performs
     *          comprehensive validation before updating persistent storage.
     *          This method is used during partial mission updates.
     * 
     * @param[in] mission_item_int MAVLink mission item containing new rally point data
     * 
     * @return MAV_MISSION_ACCEPTED if replacement successful
     * @return MAV_MISSION_INVALID if mission item format invalid
     * @return MAV_MISSION_INVALID_SEQUENCE if sequence number out of range
     * @return MAV_MISSION_DENIED if rally points disabled
     * @return MAV_MISSION_ERROR if storage operation failed
     * 
     * @warning Invalid data may corrupt existing rally point configuration
     * @note Sequence number is embedded in the mission item packet
     */
    MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t&) override WARN_IF_UNUSED;

    /**
     * @brief Append new rally point to storage
     * 
     * @details Adds a new rally point to the end of the current rally point
     *          list, expanding the total count. Performs validation of the
     *          mission item format and coordinates before committing to
     *          persistent storage.
     * 
     * @param[in] mission_item_int MAVLink mission item containing rally point data
     * 
     * @return MAV_MISSION_ACCEPTED if append successful
     * @return MAV_MISSION_INVALID if mission item format invalid
     * @return MAV_MISSION_NO_SPACE if maximum rally point limit reached
     * @return MAV_MISSION_DENIED if rally points disabled
     * @return MAV_MISSION_ERROR if storage operation failed
     * 
     * @warning Appending beyond storage limits may cause data corruption
     * @note New rally points are assigned the next available sequence number
     */
    MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t&) override WARN_IF_UNUSED;

    /**
     * @brief Retrieve rally point for transmission to ground control station
     * 
     * @details Retrieves a rally point at the specified sequence number and
     *          converts it to MAVLink mission item format for transmission.
     *          This method is called during download operations when the
     *          ground control station requests specific rally points.
     * 
     * @param[in]  seq        Rally point sequence number (0-based index)
     * @param[out] ret_packet MAVLink mission item packet to populate
     * 
     * @return MAV_MISSION_ACCEPTED if rally point retrieved successfully
     * @return MAV_MISSION_INVALID_SEQUENCE if sequence number out of range
     * @return MAV_MISSION_DENIED if rally points disabled
     * 
     * @note Coordinates are converted to WGS84 with 1E7 scaling factor
     * @warning Invalid sequence numbers may return uninitialized data
     */
    MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override WARN_IF_UNUSED;

    /**
     * @brief Rally Point Mission Protocol Implementation Notes
     * 
     * @details The rally point mission protocol implements the MAVLink mission
     *          transfer specification for rally point management. Key implementation
     *          characteristics include:
     * 
     *          Protocol Compliance:
     *          - Supports both MISSION_ITEM and MISSION_ITEM_INT message formats
     *          - Implements complete upload/download handshaking
     *          - Provides timeout and error recovery mechanisms
     *          - Maintains backwards compatibility with legacy ground stations
     * 
     *          Safety Features:
     *          - Validates all coordinate and altitude parameters
     *          - Enforces system-specific rally point limits
     *          - Provides atomic transaction semantics for uploads
     *          - Implements redundant storage with checksums
     * 
     *          Performance Characteristics:
     *          - Minimal memory allocation during transfers
     *          - Efficient EEPROM write patterns to minimize wear
     *          - Lock-free read operations for real-time access
     *          - Configurable timeout handling for unreliable links
     * 
     * @warning Rally points are safety-critical - improper configuration can
     *          result in vehicle loss or dangerous recovery behavior
     * 
     * @note Rally point storage format is backwards compatible across
     *       ArduPilot firmware versions
     * 
     * Source: libraries/GCS_MAVLink/MissionItemProtocol_Rally.h
     */
};

#endif  // HAL_RALLY_ENABLED
