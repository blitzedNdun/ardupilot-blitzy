#pragma once

#define AP_PARAM_VEHICLE_NAME plane

#include <AP_Common/AP_Common.h>

/**
 * @file Parameters.h
 * @brief ArduPlane Parameter Definitions and Management
 * 
 * @details This file contains the complete parameter schema for ArduPlane, providing
 *          configuration options for all aspects of fixed-wing autopilot operation
 *          including flight control, navigation, safety systems, and vehicle-specific
 *          behaviors. Parameters are persistent across power cycles and stored in
 *          EEPROM/Flash memory with checksums for data integrity.
 * 
 * @section param_groups Parameter Organization
 * Parameters are organized into logical groups:
 * - Flight Control: Attitude control, mixing, servo configuration
 * - Navigation: Waypoint following, terrain following, RTL behavior
 * - Safety Systems: Failsafes, geofencing, crash detection
 * - Communication: Telemetry, RC input/output, protocol settings
 * - Vehicle Configuration: Airframe setup, sensor calibration
 * - Mission Planning: Waypoint behavior, loiter parameters
 * 
 * @section param_safety Safety Considerations
 * Many parameters directly affect flight safety and vehicle stability:
 * - Control limits prevent structural damage and loss of control
 * - Failsafe parameters ensure predictable emergency behavior
 * - Sensor parameters affect navigation accuracy and reliability
 * - Power management parameters prevent battery over-discharge
 * 
 * @warning Incorrect parameter values can result in loss of vehicle control,
 *          crashes, or unsafe flight behavior. Always validate parameter changes
 *          in simulation before field deployment.
 * 
 * @note Parameter schema version changes require EEPROM format updates.
 *       Users must reload all parameters when format version changes.
 * 
 * @author ArduPilot Development Team
 * @see https://ardupilot.org/plane/docs/parameters.html
 */

/**
 * @class Parameters
 * @brief Main ArduPlane parameter container and management class
 * 
 * @details The Parameters class defines all persistent configuration options for
 *          ArduPlane operation. Parameters are automatically loaded from EEPROM
 *          at startup and saved when modified through ground control station
 *          commands or scripting interfaces.
 * 
 * @section param_types Parameter Data Types
 * - AP_Int8: 8-bit signed integer (-128 to 127)
 * - AP_Int16: 16-bit signed integer (-32768 to 32767) 
 * - AP_Int32: 32-bit signed integer
 * - AP_Float: 32-bit floating point number
 * - AP_Enum: Enumerated integer with defined valid values
 * 
 * @section param_validation Parameter Validation
 * All parameters include range checking and validation:
 * - Minimum/maximum bounds prevent invalid values
 * - Enumerated types restrict to predefined options
 * - Cross-parameter dependencies validated at runtime
 * - Safety-critical parameters require additional confirmation
 * 
 * @section param_persistence Parameter Persistence
 * Parameters are stored in non-volatile memory with:
 * - CRC checksums for corruption detection
 * - Schema versioning for format migration
 * - Atomic write operations for power-loss protection
 * - Default value fallback for corrupted parameters
 */
class Parameters {
public:

    /**
     * @brief Parameter Schema Format Version Control
     * 
     * @details The k_format_version determines EEPROM parameter compatibility and
     *          migration requirements. This value controls whether existing stored
     *          parameters are considered valid during firmware upgrades.
     * 
     * @section version_change_criteria Format Version Change Requirements
     * Change k_format_version ONLY when:
     * 1. The semantic meaning of an existing parameter changes
     * 2. A k_param_* enumeration value changes, affecting storage layout
     * 3. Parameter data type or structure modifications occur
     * 
     * @section version_impact User Impact of Version Changes  
     * Incrementing k_format_version forces ALL users to:
     * - Reload complete parameter set from defaults
     * - Reconfigure entire vehicle setup
     * - Repeat all tuning and calibration procedures
     * 
     * @warning CRITICAL: Never change this value without full understanding
     *          of migration implications. Consult senior developers before
     *          any modifications to prevent widespread user impact.
     * 
     * @note Adding new parameters typically does NOT require version changes.
     *       New parameters can use default values without affecting existing
     *       parameter storage or requiring user intervention.
     * 
     * @see Parameter migration code in AP_Param for version handling
     */

    //////////////////////////////////////////////////////////////////
    // STOP!!! DO NOT CHANGE THIS VALUE UNTIL YOU FULLY UNDERSTAND THE
    // COMMENTS ABOVE. IF UNSURE, ASK ANOTHER DEVELOPER!!!
    static const uint16_t k_format_version = 13;
    //////////////////////////////////////////////////////////////////

    /**
     * @enum ThrFailsafe  
     * @brief Throttle Failsafe Configuration Options
     * 
     * @details Defines throttle failsafe behavior when RC transmitter signal
     *          is lost or throttle drops below configured threshold. This is
     *          a critical safety system preventing flyaways and enabling
     *          predictable emergency responses.
     * 
     * @section throttle_failsafe_operation Failsafe Operation
     * The throttle failsafe monitors:
     * - RC signal presence and quality
     * - Throttle channel value compared to THR_FS_VALUE
     * - Signal timeout based on THR_TIMEOUT_SHORT/LONG
     * 
     * @section throttle_failsafe_tuning Tuning Considerations
     * - Set THR_FS_VALUE below normal idle throttle
     * - Ensure adequate timeout for temporary signal interruptions  
     * - Test failsafe behavior in safe environment before flight
     * 
     * @warning Disabled failsafe eliminates critical safety protection.
     *          Only disable for specialized applications with alternative
     *          safety systems or during specific test procedures.
     */
    enum class ThrFailsafe {
        Disabled    = 0,  ///< @brief Throttle failsafe completely disabled - no emergency action taken
        Enabled     = 1,  ///< @brief Full throttle failsafe - triggers configured emergency action (RTL/LAND)
        EnabledNoFS = 2   ///< @brief Throttle monitoring enabled but no failsafe action - logging only
    };

    /**
     * @enum Parameter Key Definitions
     * @brief Persistent storage keys for all ArduPlane parameters
     * 
     * @details This enumeration defines unique identifiers for parameter storage
     *          in EEPROM/Flash memory. Each parameter type and group has assigned
     *          key ranges to organize storage layout and enable efficient access.
     * 
     * @section key_allocation Key Range Allocation
     * - 0-9: Core system parameters (format version, major subsystems)
     * - 10-99: Miscellaneous vehicle configuration parameters
     * - 100-109: Hardware and safety system parameters  
     * - 110-119: Telemetry and communication parameters
     * - 120-129: Flight control and fly-by-wire parameters
     * - 130-149: Sensor and hardware interface parameters
     * - 150-159: Navigation and flight path parameters
     * - 160-169: Camera, mount, and payload parameters
     * - 170-199: Radio control and input/output parameters
     * - 200-209: Feed-forward gain and control mixing parameters
     * - 210-219: Flight mode configuration parameters
     * - 220-229: Waypoint and mission parameters
     * - 230-239: Additional subsystem objects
     * - 240-252: PID controller parameters (legacy)
     * - 253-256: Logging and reserved parameters
     * - 257-373: Extended parameters and modern subsystems
     * 
     * @warning Never reuse parameter keys or change enumeration values.
     *          Key changes break parameter compatibility and force complete
     *          user parameter reset. Always append new parameters to maintain
     *          backward compatibility.
     * 
     * @note Unused/deprecated parameters are marked but keys remain reserved
     *       to prevent conflicts during parameter migration and version updates.
     */
    enum {
        /**
         * @name Core System Parameters (0-9)
         * @brief Fundamental system configuration and major subsystem references
         * @{
         */
        
        /** @brief Layout version number - always key zero for compatibility */
        k_param_format_version = 0,
        
        /** @brief Software type identifier (unused - reserved for compatibility) */
        k_param_software_type, // unused;
        
        /** @brief Reset counter (unused - reserved for compatibility) */  
        k_param_num_resets, // unused
        
        /** @brief Extended Kalman Filter version 2 subsystem parameters */
        k_param_NavEKF2,
        
        /** @brief Secondary parameter group container (ParametersG2) */
        k_param_g2,
        
        /** @brief ADS-B collision avoidance system parameters */
        k_param_avoidance_adsb,
        
        /** @brief Landing system configuration and approach parameters */
        k_param_landing,
        
        /** @brief Extended Kalman Filter version 3 subsystem parameters */
        k_param_NavEKF3,
        
        /** @brief CAN bus manager and DroneCAN protocol parameters */
        k_param_can_mgr,
        
        /** @brief On-Screen Display (OSD) configuration parameters */
        k_param_osd,
        /** @} */

        /**
         * @name Miscellaneous Vehicle Configuration Parameters (10-99)
         * @brief General vehicle setup, control mixing, and operational parameters
         * @{
         */
        
        /** @brief Automatic trim adjustment (unused - reserved for compatibility) */
        k_param_auto_trim      = 10, // unused
        
        /** @brief Legacy log bitmask (unused - superseded by k_param_log_bitmask) */
        k_param_log_bitmask_old,  // unused
        
        /** @brief Pitch trim offset in degrees for level flight attitude */
        k_param_pitch_trim,
        
        /** @brief Control surface mixing mode configuration */
        k_param_mix_mode,
        
        /** @brief Elevon reverse flag (unused - moved to servo function configuration) */
        k_param_reverse_elevons, // unused
        k_param_reverse_ch1_elevon, // unused
        k_param_reverse_ch2_elevon, // unused
        
        /** @brief Flap deployment percentage for first flap position (0-100%) */
        k_param_flap_1_percent,
        
        /** @brief Airspeed threshold for first flap deployment (m/s) */
        k_param_flap_1_speed,
        
        /** @brief Flap deployment percentage for second flap position (0-100%) */
        k_param_flap_2_percent,
        
        /** @brief Airspeed threshold for second flap deployment (m/s) */
        k_param_flap_2_speed,
        
        /** @brief Reset switch channel (unused - functionality moved to RC options) */
        k_param_reset_switch_chan, // unused - moved to RC option
        
        /** @brief Manual level mode (unused - deprecated functionality) */
        k_param_manual_level, // unused
        
        /** @brief Landing pitch angle (unused - moved to AP_Landing subsystem) */
        k_param_land_pitch_cd,  // unused - moved to AP_Landing
        
        /** @brief Legacy INS parameters (deprecated - remove with next EEPROM format change) */
        k_param_ins_old,            // *** Deprecated, remove with next eeprom number change
        
        /** @brief Control stick mixing mode for assisted flight modes */
        k_param_stick_mixing,
        
        /** @brief Mission reset channel (unused - moved to RC options) */
        k_param_reset_mission_chan, // unused - moved to RC option
        
        /** @brief Landing flare altitude (unused - moved to AP_Landing) */
        k_param_land_flare_alt, // unused - moved to AP_Landing
        
        /** @brief Landing flare time (unused - moved to AP_Landing) */
        k_param_land_flare_sec, // unused - moved to AP_Landing
        
        /** @brief Minimum crosstrack distance (unused - deprecated navigation parameter) */
        k_param_crosstrack_min_distance, // unused
        
        /** @brief Ground steering via rudder (unused - deprecated functionality) */
        k_param_rudder_steer, // unused
        
        /** @brief Throttle nudge amount for manual fine-tuning (0-100%) */
        k_param_throttle_nudge,
        
        /** @brief Altitude offset for barometric altitude calibration (meters) */
        k_param_alt_offset,
        
        /** @brief Inertial Navigation System parameters group */
        k_param_ins,                // libraries/AP_InertialSensor variables
        
        /** @brief Minimum airspeed for takeoff throttle application (m/s) */
        k_param_takeoff_throttle_min_speed,
        
        /** @brief Minimum acceleration for takeoff throttle ramp (m/s²) */
        k_param_takeoff_throttle_min_accel,
        
        /** @brief Takeoff heading hold (unused - deprecated takeoff parameter) */
        k_param_takeoff_heading_hold, // unused
        
        /** @brief Maximum roll angle limit during level flight (degrees) */
        k_param_level_roll_limit,
        
        /** @brief HIL servo configuration (unused - deprecated simulation parameter) */
        k_param_hil_servos_unused,  // unused
        
        /** @brief V-tail output mixing (unused - moved to servo configuration) */
        k_param_vtail_output, // unused
        
        /** @brief Navigation controller selection (unused - automatic selection) */
        k_param_nav_controller, // unused
        
        /** @brief Elevon output mixing (unused - moved to servo configuration) */
        k_param_elevon_output, // unused
        
        /** @brief Attitude controller selection (unused - automatic selection) */
        k_param_att_controller, // unused
        
        /** @brief Control surface mixing gain (0.5-2.0) for differential control */
        k_param_mixing_gain,
        
        /** @brief Task scheduler configuration parameters */
        k_param_scheduler,
        
        /** @brief Relay output control parameters */
        k_param_relay,
        
        /** @brief Delay before takeoff throttle application (0.1-30.0 seconds) */
        k_param_takeoff_throttle_delay,
        
        /** @brief Takeoff mode configuration (was gyro calibration skip) */
        k_param_mode_takeoff, // was skip_gyro_cal
        
        /** @brief Automatic FBW steering (unused - deprecated auto mode parameter) */
        k_param_auto_fbw_steer, // unused
        
        /** @brief Maximum waypoint radius for navigation acceptance (1-32767 meters) */
        k_param_waypoint_max_radius,
        
        /** @brief Altitude threshold for ground steering activation (0-127 meters) */
        k_param_ground_steer_alt,        
        
        /** @brief Ground steering rate in degrees per second (10-360 deg/s) */
        k_param_ground_steer_dps,
        
        /** @brief Rally point distance limit (unused - deprecated parameter) */
        k_param_rally_limit_km_old, //unused anymore -- just holding this index
        
        /** @brief HIL error limit (unused - deprecated simulation parameter) */
        k_param_hil_err_limit_unused,  // unused
        
        /** @brief Sonar rangefinder (unused - superseded by rangefinder subsystem) */
        k_param_sonar_old, // unused
        
        /** @brief Data logging bitmask for message type selection */
        k_param_log_bitmask,
        
        /** @brief Board-specific hardware configuration parameters */
        k_param_BoardConfig,
        
        /** @brief RSSI signal strength range (unused - moved to rssi library) */
        k_param_rssi_range,     // unused, replaced by rssi_ library parameters
        
        /** @brief Flap input channel (unused - moved to RC_OPTION configuration) */
        k_param_flapin_channel_old,  // unused, moved to RC_OPTION
        
        /** @brief Flaperon output mixing (unused - moved to servo functions) */
        k_param_flaperon_output, // unused
        
        /** @brief GPS receiver configuration and parameters */
        k_param_gps,
        
        /** @brief Autotune aggressiveness level (1-10, higher = more aggressive) */
        k_param_autotune_level,
        
        /** @brief Rally point system configuration parameters */
        k_param_rally,
        
        /** @brief Serial port 0 baud rate (deprecated - moved to serial manager) */
        k_param_serial0_baud,           // deprecated
        
        /** @brief Serial port 1 baud rate (deprecated - moved to serial manager) */
        k_param_serial1_baud,           // deprecated
        
        /** @brief Serial port 2 baud rate (deprecated - moved to serial manager) */
        k_param_serial2_baud,           // deprecated
        
        /** @brief Takeoff tail drag elevator compensation (0-100%) */
        k_param_takeoff_tdrag_elevator,
        
        /** @brief First takeoff tail drag airspeed threshold (m/s) */
        k_param_takeoff_tdrag_speed1,
        
        /** @brief Takeoff rotation airspeed for nose wheel liftoff (m/s) */
        k_param_takeoff_rotate_speed,
        
        /** @brief Takeoff throttle application rate (%/second) */
        k_param_takeoff_throttle_slewrate,
        
        /** @brief Maximum takeoff throttle percentage (0-100%) */
        k_param_takeoff_throttle_max,
        
        /** @brief Rangefinder sensor configuration parameters */
        k_param_rangefinder,
        
        /** @brief Terrain database and following system parameters */
        k_param_terrain,
        
        /** @brief Terrain following enable flag (0=disabled, 1=enabled) */
        k_param_terrain_follow,
        
        /** @brief Stabilize pitch down angle (deprecated - moved to stab_pitch_down) */
        k_param_stab_pitch_down_cd_old, // deprecated
        
        /** @brief Minimum altitude for slope soaring engagement (meters AGL) */
        k_param_alt_slope_min,
        
        /** @brief Stabilize mode pitch down angle limit (degrees) */
        k_param_stab_pitch_down,
        
        /** @brief Terrain following lookahead distance (1-10000 meters) */
        k_param_terrain_lookahead,
        
        /** @brief FBW-A tail drag channel (unused - moved to RC options) */
        k_param_fbwa_tdrag_chan, // unused - moved to RC option
        
        /** @brief Enable rangefinder for landing approach (0=disabled, 1=enabled) */
        k_param_rangefinder_landing,
        
        /** @brief Landing flap percentage (unused - moved to AP_Landing) */
        k_param_land_flap_percent,  // unused - moved to AP_Landing
        
        /** @brief Takeoff flap deployment percentage (0-100%) */
        k_param_takeoff_flap_percent,
        
        /** @brief Flap deployment/retraction rate (%/second) */
        k_param_flap_slewrate,
        
        /** @brief Return-to-Launch automatic landing configuration */
        k_param_rtl_autoland,
        
        /** @brief Manual override channel selection for safety systems */
        k_param_override_channel,
        
        /** @brief Stall prevention system enable (0=disabled, 1=enabled) */
        k_param_stall_prevention,
        
        /** @brief Optical flow sensor configuration parameters */
        k_param_optflow,
        
        /** @brief Command Line Interface enable (unused - CLI functionality removed) */
        k_param_cli_enabled_old, // unused - CLI removed
        
        /** @brief Trim RC inputs at startup (unused - deprecated functionality) */
        k_param_trim_rc_at_start, // unused
        
        /** @brief Hardware-in-Loop mode (unused - deprecated simulation parameter) */
        k_param_hil_mode_unused,  // unused
        
        /** @brief Auto-disarm delay after landing (unused - moved to AP_Landing) */
        k_param_land_disarm_delay,  // unused - moved to AP_Landing
        
        /** @brief Maximum height for slope soaring mode (meters AGL) */
        k_param_alt_slope_max_height,
        
        /** @brief Rudder-only flight mode enable (0=disabled, 1=enabled) */
        k_param_rudder_only,
        
        /** @brief Ground Control Station 3 parameters (unused in ArduPilot-4.7) */
        k_param_gcs3_unused,               // unused in ArduPilot-4.7
        
        /** @brief GCS PID mask for telemetry transmission */
        k_param_gcs_pid_mask,
        
        /** @brief Crash detection system enable (0=disabled, 1=enabled) */
        k_param_crash_detection_enable,
        
        /** @brief Landing abort throttle enable (unused - moved to AP_Landing) */
        k_param_land_abort_throttle_enable, // unused - moved to AP_Landing
        
        /** @brief RSSI signal strength monitoring parameters */
        k_param_rssi = 97,
        
        /** @brief RPM sensor configuration parameters */
        k_param_rpm_sensor,
        
        /** @brief Parachute deployment system parameters */
        k_param_parachute,
        
        /** @brief Arming system safety checks and configuration */
        k_param_arming = 100,
        
        /** @brief Parachute deployment channel (unused - moved to RC options) */
        k_param_parachute_channel, // unused - moved to RC option
        
        /** @brief Crash detection acceleration threshold (0.5-127 m/s²) */
        k_param_crash_accel_threshold,
        
        /** @brief Safety switch override (unused - deprecated safety parameter) */
        k_param_override_safety, // unused
        
        /** @brief Landing throttle slew rate (unused - moved to AP_Landing) */
        k_param_land_throttle_slewrate, // 104 unused - moved to AP_Landing
        /** @} */

        /**
         * @name Extended Vehicle Configuration Parameters (105-109)
         * @brief Additional configuration parameters and VTOL/QuadPlane features
         * @{
         */
        
        /** @brief Geofence return altitude for breach recovery (meters AGL) */
        k_param_fence_retalt = 105,
        
        /** @brief Automatic geofence enable on arming (0=disabled, 1=enabled) */
        k_param_fence_autoenable,
        
        /** @brief Return to rally point on fence breach (0=disabled, 1=enabled) */
        k_param_fence_ret_rally,
        
        /** @brief QuadPlane attitude control parameters for VTOL operations */
        k_param_q_attitude_control,
        
        /** @brief Takeoff pitch limit reduction duration (0.1-10.0 seconds) */
        k_param_takeoff_pitch_limit_reduction_sec,
        /** @} */

        /**
         * @name Telemetry and Communication Control Parameters (110-119)
         * @brief Ground control station communication and protocol configuration
         * @{
         */
        
        /** @brief Ground Control Station 0 parameters (unused in ArduPilot-4.7) */
        k_param_gcs0_unused = 110,         // unused in ArduPilot-4.7
        
        /** @brief Ground Control Station 1 parameters (unused in ArduPilot-4.7) */
        k_param_gcs1_unused,               // unused in ArduPilot-4.7
        
        /** @brief MAVLink system ID for this vehicle (deprecated - moved to SYSID_THISMAV) */
        k_param_sysid_this_mav_old,
        
        /** @brief MAVLink system ID for ground control station (deprecated) */
        k_param_sysid_my_gcs_old,
        
        /** @brief Serial port 1 baud rate (deprecated - moved to serial manager) */
        k_param_serial1_baud_old,   // deprecated
        
        /** @brief Telemetry transmission delay (deprecated - automatic management) */
        k_param_telem_delay_old,
        
        /** @brief Serial port 0 baud rate (deprecated - moved to serial manager) */
        k_param_serial0_baud_old,   // deprecated
        
        /** @brief Ground Control Station 2 parameters (unused in ArduPilot-4.7) */
        k_param_gcs2_unused,               // unused in ArduPilot-4.7
        
        /** @brief Serial port 2 baud rate (deprecated - moved to serial manager) */
        k_param_serial2_baud_old,   // deprecated
        
        /** @brief Serial port 2 protocol selection (deprecated - moved to serial manager) */
        k_param_serial2_protocol,   // deprecated
        /** @} */

        /**
         * @name Fly-by-Wire Control Parameters (120-129)
         * @brief Assisted flight mode configuration and control limits
         * @{
         */
        
        /** @brief Minimum airspeed for fly-by-wire modes (3-30 m/s) */
        k_param_airspeed_min = 120,
        
        /** @brief Maximum airspeed for fly-by-wire modes (5-100 m/s) */
        k_param_airspeed_max,
        
        /** @brief Minimum cruise altitude floor (0-30000 meters MSL) */
        k_param_cruise_alt_floor,
        
        /** @brief Reverse elevator direction in fly-by-wire modes (0=normal, 1=reversed) */
        k_param_flybywire_elev_reverse,
        
        /** @brief Altitude control algorithm selection (unused - automatic selection) */
        k_param_alt_control_algorithm, // unused
        
        /** @brief Fly-by-wire climb rate limit (1-20 m/s) */
        k_param_flybywire_climb_rate,
        
        /** @brief Acrobatic mode roll rate limit (10-360 deg/s) */
        k_param_acro_roll_rate,
        
        /** @brief Acrobatic mode pitch rate limit (10-360 deg/s) */
        k_param_acro_pitch_rate,
        
        /** @brief Acrobatic mode attitude locking (0=disabled, 1=enabled) */
        k_param_acro_locking,
        
        /** @brief Enable reverse thrust capability (bitmask for motor channels) */
        k_param_use_reverse_thrust = 129,
        /** @} */

        //
        // 130: Sensor parameters
        //
        k_param_imu = 130,  // unused
        k_param_altitude_mix, // deprecated

        k_param_compass_enabled_deprecated,
        k_param_compass,
        k_param_battery_monitoring, // unused
        k_param_volt_div_ratio,     // unused
        k_param_curr_amp_per_volt,  // unused
        k_param_input_voltage, // deprecated, can be deleted
        k_param_pack_capacity,      // unused
        k_param_sonar_enabled_old,  // unused
        k_param_ahrs,  // AHRS group
        k_param_barometer,   // barometer ground calibration
        k_param_airspeed,           // only used for parameter conversion; AP_Airspeed parameters moved to AP_Vehicle
        k_param_curr_amp_offset,
        k_param_NavEKF,  // deprecated - remove
        k_param_mission, // mission library
        k_param_serial_manager_old, // serial manager library
        k_param_NavEKF2_old,  // deprecated - remove
        k_param_land_pre_flare_alt, // unused - moved to AP_Landing
        k_param_land_pre_flare_airspeed = 149,  // unused - moved to AP_Landing

        /**
         * @name Navigation and Flight Path Parameters (150-159)
         * @brief Core navigation limits, airspeed control, and flight envelope
         * @{
         */
        
        /** @brief Crosstrack error correction gain (unused - automatic L1 control) */
        k_param_crosstrack_gain = 150, // unused
        
        /** @brief Crosstrack entry angle threshold (unused - automatic L1 control) */
        k_param_crosstrack_entry_angle, // unused
        
        /** @brief Maximum roll angle limit for all flight modes (5-80 degrees) */
        k_param_roll_limit,
        
        /** @brief Maximum pitch up angle limit (5-60 degrees) */
        k_param_pitch_limit_max,
        
        /** @brief Maximum pitch down angle limit (-60 to -5 degrees) */
        k_param_pitch_limit_min,
        
        /** @brief Cruise airspeed for auto modes and TECS energy management (5-100 m/s) */
        k_param_airspeed_cruise,
        
        /** @brief Return-to-Launch altitude above home (0-30000 meters) */
        k_param_RTL_altitude,
        
        /** @brief Inverted flight channel selection (unused - deprecated feature) */
        k_param_inverted_flight_ch_unused, // unused
        
        /** @brief Minimum groundspeed for navigation (0.5-20 m/s) */
        k_param_min_groundspeed,
        
        /** @brief Use wind compensation for crosstrack (unused - always enabled) */
        k_param_crosstrack_use_wind, // unused
        /** @} */


        //
        // Camera and mount parameters
        //
        k_param_camera = 160,
        k_param_camera_mount,
        k_param_camera_mount2,      // unused
        k_param_adsb,
        k_param_notify,
        k_param_land_pre_flare_sec = 165,   // unused - moved to AP_Landing

        //
        // Battery monitoring parameters
        //
        k_param_battery = 166,
        k_param_rssi_pin,               // unused, replaced by rssi_ library parameters - 167
        k_param_battery_volt_pin,       // unused - 168
        k_param_battery_curr_pin,       // unused - 169

        //
        // 170: Radio settings - all unused now
        //
        k_param_rc_1_old = 170,
        k_param_rc_2_old,
        k_param_rc_3_old,
        k_param_rc_4_old,
        k_param_rc_5_old,
        k_param_rc_6_old,
        k_param_rc_7_old,
        k_param_rc_8_old,
        k_param_rc_9_old,
        k_param_rc_10_old,
        k_param_rc_11_old,

        k_param_throttle_min,
        k_param_throttle_max,
        k_param_throttle_fs_enabled,
        k_param_throttle_fs_value,
        k_param_throttle_cruise,

        k_param_fs_action_short,
        k_param_fs_action_long,
        k_param_gcs_heartbeat_fs_enabled,
        k_param_throttle_slewrate,
        k_param_throttle_suppress_manual,
        k_param_throttle_passthru_stabilize,
        k_param_rc_12_old,
        k_param_fs_batt_voltage, // unused - moved to AP_BattMonitor
        k_param_fs_batt_mah,     // unused - moved to AP_BattMonitor
        k_param_fs_timeout_short,
        k_param_fs_timeout_long,
        k_param_rc_13_old,
        k_param_rc_14_old,
        k_param_tuning,

        //
        // 200: Feed-forward gains
        //
        k_param_kff_pitch_compensation = 200, // unused
        k_param_kff_rudder_mix,
        k_param_kff_pitch_to_throttle, // unused
        k_param_kff_throttle_to_pitch,
        k_param_scaling_speed,
        k_param_quadplane,
        k_param_rtl_radius,
        k_param_land_then_servos_neutral,   // unused - moved to AP_Landing
        k_param_rc_15_old,
        k_param_rc_16_old,

        //
        // 210: flight modes
        //
        k_param_flight_mode_channel = 210,
        k_param_flight_mode1,
        k_param_flight_mode2,
        k_param_flight_mode3,
        k_param_flight_mode4,
        k_param_flight_mode5,
        k_param_flight_mode6,
        k_param_initial_mode,
        k_param_land_slope_recalc_shallow_threshold,    // unused - moved to AP_Landing
        k_param_land_slope_recalc_steep_threshold_to_abort, // unused - moved to AP_Landing

        //
        // 220: Waypoint data
        //
        k_param_waypoint_mode = 220, // unused
        k_param_command_total,  // unused
        k_param_command_index,  // unused
        k_param_waypoint_radius,
        k_param_loiter_radius,
        k_param_fence_action,
        k_param_fence_total,
        k_param_fence_channel, // unused - moved to RC option
        k_param_fence_minalt,
        k_param_fence_maxalt,

        // other objects
        k_param_sitl = 230,
        k_param_afs,
        k_param_rollController,
        k_param_pitchController,
        k_param_yawController,
        k_param_L1_controller,
        k_param_rcmap,
        k_param_TECS_controller,
        k_param_rally_total_old,  //unused
        k_param_steerController,

        //
        // 240: PID Controllers
        k_param_pidNavRoll = 240, // unused
        k_param_pidServoRoll, // unused
        k_param_pidServoPitch, // unused
        k_param_pidNavPitchAirspeed, // unused
        k_param_pidServoRudder, // unused
        k_param_pidTeThrottle, // unused
        k_param_pidNavPitchAltitude, // unused
        k_param_pidWheelSteer, // unused

        k_param_mixing_offset,
        k_param_dspoiler_rud_rate,
        k_param_airspeed_stall,

        k_param_logger = 253, // Logging Group

        // 254,255: reserved

        k_param_vehicle = 257, // vehicle common block of parameters
        k_param_gcs4_unused,               // unused in ArduPilot-4.7
        k_param_gcs5_unused,               // unused in ArduPilot-4.7
        k_param_gcs6_unused,               // unused in ArduPilot-4.7
        k_param_fence,         // vehicle fence - unused
        k_param_acro_yaw_rate,
        k_param_takeoff_throttle_max_t,
        k_param_autotune_options,
        k_param_takeoff_throttle_min,
        k_param_takeoff_options,
        k_param_takeoff_throttle_idle,

        k_param_pullup = 270,
        k_param_quicktune,
        k_param_mode_autoland,
        k_param__gcs,

    };

    /**
     * @name Core Parameter Variables
     * @brief Actual parameter storage variables with validation and operational ranges
     * @{
     */

    /**
     * @brief Parameter schema format version for EEPROM compatibility
     * @details Internal version tracking for parameter storage layout. This value
     *          must match k_format_version for parameters to be considered valid
     *          during firmware startup and upgrade procedures.
     * @range Fixed at compile time (currently 13)
     * @units Integer version number
     * @readonly User cannot modify this value
     */
    AP_Int16 format_version;

    /**
     * @brief Return-to-Launch automatic landing configuration
     * @details Controls whether RTL mode automatically transitions to landing
     *          when reaching the home location, providing predictable RTL behavior
     *          for different operational requirements.
     * @range See RtlAutoland enumeration values  
     * @units Enumerated option
     * @default Typically RtlAutoland::RTL_THEN_DO_LAND
     */
    AP_Enum<RtlAutoland> rtl_autoland;

    /**
     * @brief Crash detection acceleration threshold for impact detection
     * @details Maximum acceleration threshold for crash detection system. When
     *          exceeded, vehicle assumes a crash has occurred and activates
     *          crash response procedures including motor shutdown.
     * @range 0.5-127 m/s²
     * @units m/s² (meters per second squared)
     * @default 25 m/s²
     * @warning Lower values may cause false crash detection during aggressive
     *          maneuvers. Higher values may fail to detect actual crashes.
     */
    AP_Int8  crash_accel_threshold;

    /**
     * @name Feed-Forward Control Gains
     * @brief Advanced control mixing and compensation parameters
     * @{
     */

    /**
     * @brief Rudder mixing coefficient for coordinated turns
     * @details Amount of rudder input automatically applied during aileron
     *          control inputs to maintain coordinated flight and reduce
     *          adverse yaw effects during turns.
     * @range 0.0-2.0
     * @units Dimensionless ratio
     * @default 0.5
     * @tuning Increase for aircraft with strong adverse yaw characteristics
     */
    AP_Float kff_rudder_mix;

    /**
     * @brief Pitch-to-throttle compensation gain (unused in current implementation)
     * @details Historical parameter for pitch attitude affecting throttle output.
     *          Modern TECS controller handles energy management automatically.
     * @range 0.0-5.0
     * @units Dimensionless
     * @deprecated Use TECS controller parameters instead
     */
    AP_Float kff_pitch_to_throttle;

    /**
     * @brief Throttle-to-pitch compensation for altitude maintenance
     * @details Pitch adjustment applied when throttle changes to maintain
     *          altitude during throttle transitions. Helps compensate for
     *          power-induced pitch changes in some aircraft configurations.
     * @range 0.0-5.0
     * @units Degrees per throttle percent
     * @default 0.0 (disabled)
     * @tuning Adjust based on aircraft's power-pitch coupling characteristics
     */
    AP_Float kff_throttle_to_pitch;

    /**
     * @brief Ground steering activation altitude threshold
     * @details Maximum altitude above ground level where ground steering
     *          via rudder is active. Above this altitude, rudder control
     *          reverts to normal flight yaw control.
     * @range 0-127 meters AGL
     * @units Meters above ground level
     * @default 0 (ground steering disabled)
     * @safety Essential for preventing ground steering during flight
     */
    AP_Float ground_steer_alt;

    /**
     * @brief Ground steering maximum turn rate
     * @details Maximum turning rate when ground steering is active,
     *          preventing excessive ground turning speeds that could
     *          cause loss of control or structural stress.
     * @range 10-360 degrees/second
     * @units Degrees per second
     * @default 90 deg/s
     * @safety Higher values may cause loss of directional control on ground
     */
    AP_Int16 ground_steer_dps;

    /**
     * @brief Stabilize mode pitch down angle limit
     * @details Maximum nose-down pitch angle allowed in STABILIZE mode
     *          to prevent excessive dive angles and maintain safe flight
     *          envelope during manual control.
     * @range 0-60 degrees
     * @units Degrees
     * @default 5.0 degrees
     * @safety Critical for preventing dangerous dive attitudes in manual modes
     */
    AP_Float stab_pitch_down;
    /** @} */

    /**
     * @brief Reference airspeed for control surface scaling
     * @details Airspeed used as reference for control surface effectiveness
     *          scaling. Control surface deflections are adjusted based on
     *          current airspeed relative to this reference value.
     * @range 5-100 m/s
     * @units Meters per second
     * @default 15 m/s
     * @tuning Should match typical cruise airspeed for optimal control response
     */
    AP_Float scaling_speed;

    /**
     * @name Waypoint Navigation Parameters
     * @brief Mission execution and navigation behavior configuration
     * @{
     */

    /**
     * @brief Waypoint acceptance radius for navigation
     * @details Horizontal distance from waypoint center considered as
     *          "waypoint reached" for mission progression. Smaller values
     *          require more precise navigation but may cause loiter issues.
     * @range 1-32767 meters
     * @units Meters
     * @default 15 meters
     * @tuning Balance between precision requirements and navigation stability
     */
    AP_Int16 waypoint_radius;

    /**
     * @brief Maximum waypoint acceptance radius safety limit
     * @details Upper limit for waypoint radius to prevent excessively large
     *          acceptance zones that could compromise mission accuracy.
     *          Overrides waypoint_radius if set to smaller value.
     * @range 1-32767 meters  
     * @units Meters
     * @default 32767 (effectively unlimited)
     * @safety Prevents accidentally large acceptance radii from compromising precision
     */
    AP_Int16 waypoint_max_radius;

    /**
     * @brief Return-to-Launch approach radius  
     * @details Radius of circular approach pattern when returning to launch
     *          location. Larger values provide gentler approach but require
     *          more airspace. Zero disables circular approach.
     * @range 0-32767 meters
     * @units Meters  
     * @default 0 (direct approach)
     * @safety Ensure adequate clearance from obstacles in approach area
     */
    AP_Int16 rtl_radius;
    /** @} */

    /**
     * @name Fly-by-Wire Configuration Parameters
     * @brief Assisted flight mode behavior and control settings
     * @{
     */

    /**
     * @brief Reverse elevator direction in fly-by-wire modes
     * @details Inverts elevator response in FBW modes for aircraft with
     *          reversed elevator installation or control requirements.
     * @range 0 (normal) or 1 (reversed)
     * @units Boolean flag
     * @default 0 (normal elevator direction)
     * @warning Incorrect setting causes inverted pitch control
     */
    AP_Int8 flybywire_elev_reverse;

    /**
     * @brief Fly-by-wire maximum climb rate limit
     * @details Maximum vertical climb rate in fly-by-wire altitude hold modes.
     *          Prevents excessive climb rates that could lead to stall or
     *          structural stress during aggressive altitude commands.
     * @range 1-20 m/s
     * @units Meters per second
     * @default 2 m/s
     * @safety Lower values provide gentler climbs, higher values allow more aggressive responses
     */
    AP_Int8 flybywire_climb_rate;
    /** @} */

    /**
     * @name Throttle Control Parameters
     * @brief Engine power management and failsafe configuration
     * @{
     */

    /**
     * @brief Suppress manual throttle in assisted modes
     * @details Prevents manual throttle input from affecting engine power
     *          in automated flight modes, allowing autopilot full throttle
     *          authority for energy management.
     * @range 0 (allow manual throttle) or 1 (suppress manual)
     * @units Boolean flag
     * @default 0 (manual throttle allowed)
     * @safety Consider pilot override requirements for emergency situations
     */
    AP_Int8 throttle_suppress_manual;

    /**
     * @brief Enable throttle passthrough in STABILIZE mode
     * @details Allows manual throttle control in STABILIZE mode instead of
     *          automated throttle management, providing direct engine control
     *          while maintaining attitude stabilization.
     * @range 0 (auto throttle) or 1 (manual passthrough)
     * @units Boolean flag
     * @default 0 (automatic throttle control)
     * @note Manual throttle requires pilot management of airspeed and energy
     */
    AP_Int8 throttle_passthru_stabilize;

    /**
     * @brief Throttle failsafe system configuration
     * @details Defines throttle failsafe behavior when RC signal is lost
     *          or throttle drops below threshold value. Critical safety
     *          system for preventing flyaways and ensuring predictable
     *          emergency responses.
     * @range See ThrFailsafe enumeration
     * @units Enumerated option
     * @default ThrFailsafe::Enabled
     * @warning Disabling removes critical safety protection
     */
    AP_Enum<ThrFailsafe> throttle_fs_enabled;

    /**
     * @brief Throttle failsafe trigger threshold
     * @details RC throttle PWM value below which throttle failsafe is
     *          triggered. Should be set below normal flight idle but
     *          above RC transmitter shutdown value.
     * @range 800-2200 microseconds
     * @units Microseconds PWM
     * @default 950 microseconds
     * @critical Must be properly calibrated to prevent false triggers
     */
    AP_Int16 throttle_fs_value;

    /**
     * @brief Manual throttle fine adjustment amount
     * @details Percentage adjustment applied to throttle output for
     *          fine-tuning power settings during flight. Allows temporary
     *          power adjustments without changing cruise settings.
     * @range 0-100 percent
     * @units Percent throttle adjustment
     * @default 0 (no adjustment)
     * @note Temporary adjustment - does not affect stored parameters
     */
    AP_Int8 throttle_nudge;

    /**
     * @brief Reverse thrust enable bitmask
     * @details Bitmask defining which motor channels support reverse thrust
     *          capability for enhanced control authority during landing
     *          approach and ground operations.
     * @range 0-0xFFFFFFFF (bitmask)
     * @units Channel bitmask (bit per motor channel)
     * @default 0 (no reverse thrust)
     * @safety Requires proper ESC configuration and testing
     */
    AP_Int32 use_reverse_thrust;
    /** @} */

    /**
     * @name Failsafe System Parameters
     * @brief Emergency response configuration for system failures
     * @{
     */

    /**
     * @brief Short-term failsafe action selection
     * @details Emergency action taken when short-term failsafe conditions
     *          are detected (RC signal loss, GCS communication loss).
     *          Provides immediate response to communication failures.
     * @range 0-4 (NONE, RTL, LAND, TERMINATE, PARACHUTE)
     * @units Enumerated action
     * @default 1 (RTL - Return to Launch)
     * @critical Ensure action is appropriate for operational environment
     */
    AP_Int8 fs_action_short;

    /**
     * @brief Long-term failsafe action selection  
     * @details Emergency action taken when long-term failsafe conditions
     *          persist beyond timeout period. Typically more aggressive
     *          than short-term action to ensure vehicle recovery.
     * @range 0-4 (NONE, RTL, LAND, TERMINATE, PARACHUTE)
     * @units Enumerated action
     * @default 2 (LAND - Emergency landing)
     * @critical Must ensure safe vehicle recovery when all else fails
     */
    AP_Int8 fs_action_long;

    /**
     * @brief Short-term failsafe timeout duration
     * @details Time delay before short-term failsafe action is triggered
     *          after failsafe condition detection. Prevents false triggers
     *          from temporary signal interruptions.
     * @range 1.0-30.0 seconds
     * @units Seconds
     * @default 1.5 seconds
     * @tuning Balance between false trigger prevention and response speed
     */
    AP_Float fs_timeout_short;

    /**
     * @brief Long-term failsafe timeout duration
     * @details Additional time delay after short-term failsafe before
     *          long-term action is triggered. Allows time for short-term
     *          action to resolve situation before more drastic measures.
     * @range 1.0-300.0 seconds
     * @units Seconds
     * @default 20.0 seconds
     * @safety Longer timeouts allow more recovery time but delay final action
     */
    AP_Float fs_timeout_long;

    /**
     * @brief Ground Control Station heartbeat failsafe enable
     * @details Enables failsafe activation when GCS MAVLink heartbeat messages
     *          are not received within timeout period. Protects against
     *          loss of ground control station communication.
     * @range 0 (disabled) or 1 (enabled)
     * @units Boolean flag
     * @default 0 (disabled)
     * @note Requires reliable GCS communication to prevent false triggers
     */
    AP_Int8 gcs_heartbeat_fs_enabled;
    /** @} */

    /**
     * @name Flight Mode Configuration Parameters
     * @brief Flight mode selection and channel assignment
     * @{
     */

    /**
     * @brief RC channel for flight mode selection switch
     * @details RC input channel number (1-16) used for flight mode switching.
     *          Channel PWM values are mapped to specific flight modes based
     *          on configured mode positions.
     * @range 1-16 (RC channel number)
     * @units RC channel number
     * @default 8 (channel 8)
     * @critical Ensure switch positions are properly configured and tested
     */
    AP_Int8 flight_mode_channel;

    /**
     * @brief Flight mode for switch position 1
     * @details Flight mode activated when mode switch is in position 1
     *          (lowest PWM range ~1000-1230μs). Typically assigned to
     *          manual or stabilized flight mode.
     * @range 0-20 (flight mode enumeration)
     * @units Flight mode number
     * @default 0 (MANUAL mode)
     * @safety Ensure safe manual control mode for emergency situations
     */
    AP_Int8 flight_mode1;

    /**
     * @brief Flight mode for switch position 2
     * @details Flight mode activated when mode switch is in position 2
     *          (mid-low PWM range ~1230-1360μs).
     * @range 0-20 (flight mode enumeration)  
     * @units Flight mode number
     * @default 2 (FLY_BY_WIRE_A mode)
     */
    AP_Int8 flight_mode2;

    /**
     * @brief Flight mode for switch position 3  
     * @details Flight mode activated when mode switch is in position 3
     *          (middle PWM range ~1360-1490μs).
     * @range 0-20 (flight mode enumeration)
     * @units Flight mode number
     * @default 3 (FLY_BY_WIRE_B mode)
     */
    AP_Int8 flight_mode3;

    /**
     * @brief Flight mode for switch position 4
     * @details Flight mode activated when mode switch is in position 4
     *          (mid-high PWM range ~1490-1620μs).
     * @range 0-20 (flight mode enumeration)
     * @units Flight mode number
     * @default 10 (AUTO mode)
     */
    AP_Int8 flight_mode4;

    /**
     * @brief Flight mode for switch position 5
     * @details Flight mode activated when mode switch is in position 5
     *          (high PWM range ~1620-1749μs).
     * @range 0-20 (flight mode enumeration)
     * @units Flight mode number  
     * @default 11 (RTL mode)
     */
    AP_Int8 flight_mode5;

    /**
     * @brief Flight mode for switch position 6
     * @details Flight mode activated when mode switch is in position 6
     *          (highest PWM range ~1750-2000μs). Often assigned to
     *          autonomous or emergency modes.
     * @range 0-20 (flight mode enumeration)
     * @units Flight mode number
     * @default 17 (LOITER mode)
     */
    AP_Int8 flight_mode6;

    /**
     * @brief Initial flight mode at startup
     * @details Flight mode automatically selected when vehicle is powered on
     *          and armed. Should be a safe manual control mode to prevent
     *          unexpected autonomous behavior.
     * @range 0-20 (flight mode enumeration)
     * @units Flight mode number
     * @default 0 (MANUAL mode)
     * @safety Critical - must be safe mode for pilot control
     */
    AP_Int8 initial_mode;
    /** @} */

    /**
     * @name Navigational Maneuvering Limits
     * @brief Control limits and performance boundaries for flight operations
     * @{
     */

    /**
     * @brief Barometric altitude offset calibration
     * @details Altitude correction applied to barometric readings to
     *          compensate for local pressure variations and ensure
     *          accurate altitude references.
     * @range -32768 to 32767 meters
     * @units Meters
     * @default 0 (no offset)
     * @calibration Set based on known altitude reference during ground calibration
     */
    AP_Int16 alt_offset;

    /**
     * @brief Acrobatic mode maximum roll rate
     * @details Maximum roll angular velocity allowed in acrobatic flight
     *          modes. Higher values enable more aggressive aerobatic
     *          maneuvers but require greater pilot skill.
     * @range 10-360 degrees/second
     * @units Degrees per second
     * @default 180 deg/s
     * @safety Lower values provide gentler control for inexperienced pilots
     */
    AP_Int16 acro_roll_rate;

    /**
     * @brief Acrobatic mode maximum pitch rate
     * @details Maximum pitch angular velocity allowed in acrobatic flight
     *          modes. Controls aggressiveness of pitch maneuvers and
     *          prevents excessive nose-up or nose-down rates.
     * @range 10-360 degrees/second
     * @units Degrees per second
     * @default 180 deg/s
     * @safety Excessive pitch rates can lead to stall or structural stress
     */
    AP_Int16 acro_pitch_rate;

    /**
     * @brief Acrobatic mode maximum yaw rate
     * @details Maximum yaw angular velocity allowed in acrobatic flight
     *          modes. Controls rudder authority and spin/turn rates
     *          during aerobatic sequences.
     * @range 10-360 degrees/second
     * @units Degrees per second
     * @default 90 deg/s
     * @note Lower than roll/pitch rates due to typical rudder authority limits
     */
    AP_Int16 acro_yaw_rate;

    /**
     * @brief Acrobatic mode attitude locking enable
     * @details Enables automatic attitude hold when pilot releases control
     *          sticks in acrobatic mode. Helps maintain stable flight
     *          attitude during complex maneuvers.
     * @range 0 (disabled) or 1 (enabled)
     * @units Boolean flag
     * @default 1 (enabled)
     * @pilot_aid Reduces pilot workload during sustained acrobatic flight
     */
    AP_Int8  acro_locking;
    /** @} */

    /**
     * @name Miscellaneous Configuration Parameters
     * @brief Additional vehicle setup and control mixing options
     * @{
     */

    /**
     * @brief Rudder-only flight mode enable
     * @details Enables flight mode using only rudder control without
     *          aileron authority. Specialized configuration for aircraft
     *          with rudder-only lateral control systems.
     * @range 0 (disabled) or 1 (enabled)
     * @units Boolean flag
     * @default 0 (normal aileron control)
     * @aircraft_specific Only applicable to aircraft designed for rudder-only control
     */
    AP_Int8 rudder_only;

    /**
     * @brief Control surface mixing gain
     * @details Overall gain factor applied to control surface mixing
     *          calculations. Affects authority and responsiveness of
     *          all control surface outputs simultaneously.
     * @range 0.5-2.0
     * @units Dimensionless gain multiplier
     * @default 1.0 (no additional gain)
     * @tuning Adjust based on control surface authority and desired responsiveness
     */
    AP_Float mixing_gain;

    /**
     * @brief Control mixing offset adjustment
     * @details Fixed offset added to control mixing calculations to
     *          compensate for control surface rigging or trim requirements.
     *          Applied before gain multiplication.
     * @range -32768 to 32767 
     * @units Servo PWM microseconds
     * @default 0 (no offset)
     * @calibration Set based on measured control surface neutral positions
     */
    AP_Int16 mixing_offset;

    /**
     * @brief Differential spoiler rudder rate
     * @details Rate of differential spoiler deployment for yaw control
     *          when spoilers are used as rudder replacement or augmentation.
     *          Higher values provide stronger yaw authority.
     * @range 0-32767
     * @units Spoiler deflection per rudder input
     * @default 0 (no differential spoiler)
     * @aircraft_specific Only applicable to aircraft with spoiler systems
     */
    AP_Int16 dspoiler_rud_rate;

    /**
     * @brief Data logging message selection bitmask
     * @details Bitmask controlling which message types are recorded in
     *          onboard data logs. Each bit enables/disables specific
     *          log message categories for performance and storage optimization.
     * @range 0-0xFFFFFFFF (32-bit bitmask)
     * @units Message type bitmask
     * @default All essential messages enabled
     * @storage Higher logging rates increase storage requirements
     */
    AP_Int32 log_bitmask;

    /**
     * @brief Return-to-Launch altitude above home location
     * @details Target altitude maintained during RTL flight, measured
     *          above the home location. Vehicle climbs/descends to this
     *          altitude before proceeding to home coordinates.
     * @range 0-30000 meters
     * @units Meters above home
     * @default 100 meters
     * @safety Ensure adequate obstacle clearance for entire RTL path
     */
    AP_Float RTL_altitude;

    /**
     * @brief Aircraft pitch trim offset for level flight
     * @details Pitch angle offset applied to achieve level flight attitude.
     *          Compensates for center-of-gravity variations and aircraft
     *          rigging to maintain proper flight attitude.
     * @range -45.0 to 45.0 degrees
     * @units Degrees
     * @default 0.0 degrees
     * @calibration Set during initial flight testing for neutral elevator trim
     */
    AP_Float pitch_trim;

    /**
     * @brief Minimum cruise altitude floor restriction
     * @details Lowest altitude allowed for cruise flight modes. Provides
     *          terrain clearance safety margin during automated flight
     *          operations and navigation between waypoints.
     * @range 0-30000 meters MSL
     * @units Meters above mean sea level
     * @default 0 (no restriction)
     * @safety Critical for terrain avoidance in mountainous areas
     */
    AP_Float cruise_alt_floor;
    /** @} */

    /**
     * @name Flap Configuration Parameters
     * @brief Multi-position flap system setup and operation
     * @{
     */

    /**
     * @brief First flap position deployment percentage
     * @details Flap deflection percentage for first detent position,
     *          typically used for takeoff configuration providing
     *          increased lift with minimal drag penalty.
     * @range 0-100 percent
     * @units Percent of maximum flap deflection
     * @default 0 (no flaps)
     * @aircraft_specific Adjust based on aircraft flap system design
     */
    AP_Int8 flap_1_percent;

    /**
     * @brief Airspeed threshold for first flap deployment
     * @details Maximum airspeed for automatic first flap deployment.
     *          Flaps extend when airspeed drops below this value,
     *          providing additional lift during low-speed flight.
     * @range 3-100 m/s
     * @units Meters per second
     * @default 0 (speed-based deployment disabled)
     * @safety Ensure flap speed limits are not exceeded
     */
    AP_Int8 flap_1_speed;

    /**
     * @brief Second flap position deployment percentage
     * @details Flap deflection percentage for second detent position,
     *          typically used for landing configuration providing
     *          maximum lift and drag for approach control.
     * @range 0-100 percent
     * @units Percent of maximum flap deflection
     * @default 0 (no flaps)
     * @aircraft_specific Adjust based on approach and landing requirements
     */
    AP_Int8 flap_2_percent;

    /**
     * @brief Airspeed threshold for second flap deployment
     * @details Maximum airspeed for automatic second flap deployment.
     *          Typically lower than first flap speed for landing
     *          approach configuration with full flap authority.
     * @range 3-100 m/s
     * @units Meters per second
     * @default 0 (speed-based deployment disabled)
     * @safety Critical for structural protection during high-drag configuration
     */
    AP_Int8 flap_2_speed;

    /**
     * @brief Takeoff flap deployment percentage
     * @details Flap deflection used during takeoff sequence to improve
     *          lift generation and reduce takeoff distance. Automatically
     *          retracted after successful takeoff completion.
     * @range 0-100 percent
     * @units Percent of maximum flap deflection
     * @default 0 (no takeoff flaps)
     * @performance Improves short-field takeoff performance
     */
    AP_Int8 takeoff_flap_percent;

    /**
     * @brief Control stick mixing mode for assisted flight
     * @details Defines how manual pilot control inputs are mixed with
     *          autopilot commands in assisted flight modes, providing
     *          seamless transition between manual and automated control.
     * @range See StickMixing enumeration values
     * @units Enumerated mixing mode
     * @default Typically FLY_BY_WIRE mixing
     * @pilot_interface Critical for pilot-autopilot interaction behavior
     */
    AP_Enum<StickMixing> stick_mixing;
    /** @} */

    /**
     * @name Takeoff Performance Parameters
     * @brief Automated takeoff sequence configuration and limits
     * @{
     */

    /**
     * @brief Minimum airspeed for takeoff throttle application
     * @details Airspeed threshold below which takeoff throttle limits
     *          are enforced. Prevents full throttle application until
     *          adequate control authority is achieved.
     * @range 3-30 m/s
     * @units Meters per second
     * @default 0 (no speed restriction)
     * @safety Ensures control authority before high power application
     */
    AP_Float takeoff_throttle_min_speed;

    /**
     * @brief Minimum acceleration for takeoff throttle application
     * @details Required forward acceleration before full throttle is
     *          applied during takeoff sequence. Ensures propulsion
     *          system effectiveness before power increase.
     * @range 0.1-10.0 m/s²
     * @units Meters per second squared
     * @default 0 (no acceleration restriction)
     * @performance Optimizes takeoff roll distance and safety
     */
    AP_Float takeoff_throttle_min_accel;

    /**
     * @brief Takeoff throttle application delay
     * @details Time delay before throttle increase during takeoff sequence.
     *          Allows stabilization of flight controls and attitude
     *          before power application for safer takeoff execution.
     * @range 0.1-30.0 seconds
     * @units Seconds
     * @default 2.0 seconds
     * @safety Prevents power application before control stabilization
     */
    AP_Int8 takeoff_throttle_delay;

    /**
     * @brief Takeoff tail-dragger elevator compensation
     * @details Elevator deflection percentage applied during ground roll
     *          for tailwheel aircraft to maintain proper ground attitude
     *          and prevent nose-over during acceleration.
     * @range 0-100 percent
     * @units Percent elevator deflection
     * @default 0 (no compensation)
     * @taildragger_specific Critical for tailwheel aircraft ground handling
     */
    AP_Int8 takeoff_tdrag_elevator;

    /**
     * @brief First takeoff tail-dragger airspeed threshold
     * @details Airspeed at which initial tail-dragger elevator compensation
     *          transitions to reduced deflection, allowing proper rotation
     *          attitude development during takeoff roll.
     * @range 0-50 m/s
     * @units Meters per second
     * @default 0 (no transition)
     * @taildragger_specific Optimizes ground roll control transition
     */
    AP_Float takeoff_tdrag_speed1;

    /**
     * @brief Takeoff rotation airspeed for nose wheel liftoff
     * @details Target airspeed for elevator input to achieve liftoff
     *          attitude during takeoff sequence. Critical for proper
     *          takeoff timing and angle of attack control.
     * @range 5-50 m/s
     * @units Meters per second
     * @default 0 (no automatic rotation)
     * @critical Incorrect values can cause hard landings or stalls
     */
    AP_Float takeoff_rotate_speed;

    /**
     * @brief Takeoff throttle application rate limit
     * @details Maximum rate of throttle increase during takeoff sequence
     *          to prevent shock loads on propulsion system and provide
     *          smooth power application for controlled acceleration.
     * @range 1-100 percent/second
     * @units Percent throttle per second
     * @default 0 (no rate limiting)
     * @mechanical Protects propulsion system from sudden loads
     */
    AP_Int8 takeoff_throttle_slewrate;

    /**
     * @brief Takeoff pitch limit reduction duration
     * @details Time period during which pitch angle limits are relaxed
     *          from normal flight limits to allow proper climb attitude
     *          establishment during takeoff sequence.
     * @range 0.1-10.0 seconds
     * @units Seconds
     * @default 2.0 seconds
     * @safety Balances takeoff performance with angle of attack protection
     */
    AP_Float takeoff_pitch_limit_reduction_sec;

    /**
     * @brief Level flight maximum roll angle limit
     * @details Maximum bank angle allowed during level flight modes
     *          to maintain comfortable passenger experience and prevent
     *          excessive load factors during routine navigation.
     * @range 5-80 degrees
     * @units Degrees
     * @default 25 degrees
     * @comfort Lower values provide gentler turns for passenger operations
     */
    AP_Int8 level_roll_limit;
    /** @} */

    /**
     * @name Terrain Following Parameters
     * @brief Advanced terrain-relative navigation configuration
     * @{
     */

#if AP_TERRAIN_AVAILABLE
    /**
     * @brief Terrain following system enable
     * @details Enables terrain-relative altitude control using terrain
     *          database or rangefinder inputs for consistent ground
     *          clearance during navigation and mission execution.
     * @range 0 (disabled) or 1 (enabled)
     * @units Boolean flag
     * @default 0 (disabled)
     * @requires Terrain database or rangefinder sensor
     */
    AP_Int32 terrain_follow;

    /**
     * @brief Terrain following lookahead distance
     * @details Forward distance for terrain elevation prediction during
     *          terrain following operations. Larger values provide smoother
     *          altitude transitions over varying terrain profiles.
     * @range 1-10000 meters
     * @units Meters
     * @default 2000 meters
     * @performance Balance between responsiveness and smoothness
     */
    AP_Int16 terrain_lookahead;
#endif

    /**
     * @brief Minimum altitude for slope soaring engagement
     * @details Lowest altitude above ground level where slope soaring
     *          algorithms are activated. Provides safety margin above
     *          terrain during autonomous soaring flight operations.
     * @range 10-1000 meters AGL
     * @units Meters above ground level
     * @default 50 meters
     * @soaring_specific Critical for autonomous soaring safety
     */
    AP_Int16 alt_slope_min;

    /**
     * @brief Maximum slope soaring altitude limit
     * @details Upper altitude limit for slope soaring mode to prevent
     *          excessive climb during favorable lift conditions and
     *          maintain reasonable operational envelope.
     * @range 100-10000 meters AGL
     * @units Meters above ground level
     * @default 1000 meters
     * @airspace Ensure compliance with airspace restrictions
     */
    AP_Float alt_slope_max_height;

    /**
     * @brief Enable rangefinder for landing approach
     * @details Activates rangefinder sensor for precision altitude control
     *          during landing approach, providing accurate height above
     *          ground measurements for flare timing and touchdown.
     * @range 0 (disabled) or 1 (enabled)
     * @units Boolean flag
     * @default 0 (barometric altitude only)
     * @precision Improves landing accuracy and safety
     */
    AP_Int8 rangefinder_landing;

    /**
     * @brief Flap deployment and retraction rate limit
     * @details Maximum rate of flap position change to prevent
     *          structural stress and provide smooth aerodynamic
     *          transitions during configuration changes.
     * @range 1-100 percent/second
     * @units Percent deflection per second
     * @default 25 percent/second
     * @structural Protects flap mechanisms from excessive loads
     */
    AP_Int8 flap_slewrate;
    /** @} */

#if HAL_WITH_IO_MCU
    /**
     * @brief Manual override channel for safety systems
     * @details RC channel providing direct manual override of automated
     *          systems for emergency pilot intervention. Critical safety
     *          feature ensuring pilot authority in all flight conditions.
     * @range 1-16 (RC channel number)
     * @units RC channel number
     * @default 0 (no override channel)
     * @safety Essential for emergency pilot control authority
     */
    AP_Int8 override_channel;
#endif

    /**
     * @brief Ground Control Station PID telemetry mask
     * @details Bitmask controlling which PID controller parameters and
     *          performance data are transmitted to ground control station
     *          for real-time monitoring and tuning operations.
     * @range 0-0xFFFF (16-bit bitmask)
     * @units PID controller bitmask
     * @default 0 (no PID telemetry)
     * @tuning Enables remote PID monitoring and adjustment
     */
    AP_Int16 gcs_pid_mask;
    /** @} */
};

/**
 * @class ParametersG2
 * @brief Extended ArduPlane parameter container for additional functionality
 * 
 * @details ParametersG2 provides overflow storage for ArduPlane parameters beyond
 *          the 256 key limitation of the primary Parameters class. This secondary
 *          parameter group contains modern subsystem parameters, advanced features,
 *          and recently added functionality while maintaining compatibility with
 *          the existing parameter storage architecture.
 * 
 * @section param_g2_organization Parameter Organization Strategy
 * The G2 parameter group contains:
 * - Modern subsystem integration (RC channels, servo configuration)
 * - Advanced flight capabilities (precision landing, soaring, follow-me)
 * - Optional hardware support (landing gear, ICE engines, buttons)
 * - Enhanced control features (battery compensation, expo curves)
 * - Development and experimental parameters
 * 
 * @section param_g2_compilation Conditional Compilation
 * Many G2 parameters use conditional compilation (#if directives) to include
 * only relevant parameters based on:
 * - Hardware availability (HAL feature flags)
 * - Feature compilation options (AP_* feature flags)
 * - Board capabilities and resource constraints
 * - Optional subsystem integration
 * 
 * @section param_g2_migration Parameter Migration Strategy
 * G2 parameters provide:
 * - Forward compatibility for new features
 * - Isolated parameter spaces for experimental functionality
 * - Gradual migration path for complex subsystems
 * - Reduced impact on legacy parameter storage
 * 
 * @warning G2 parameters may have different persistence and migration
 *          behavior compared to main Parameters class. Verify feature
 *          availability before depending on specific G2 parameters.
 * 
 * @note Unused parameters maintain storage slots for compilation
 *       compatibility when optional features are disabled.
 */
class ParametersG2 {
public:
    /**
     * @brief ParametersG2 constructor
     * @details Initializes extended parameter group with default values
     *          and establishes parameter metadata for storage management.
     */
    ParametersG2(void);

    /**
     * @brief Parameter group metadata for AP_Param integration
     * @details Static array containing parameter information for automatic
     *          parameter loading, saving, and ground control station integration.
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Compilation compatibility placeholder
     * @details Unused integer maintained for compilation compatibility when
     *          all conditional features are disabled, preventing empty
     *          class structure compilation errors.
     */
    uint8_t unused_integer;

    /**
     * @name Optional Hardware Interface Parameters
     * @brief Hardware-specific subsystem integration parameters
     * @{
     */

#if HAL_BUTTON_ENABLED
    /**
     * @brief Hardware button input interface
     * @details Pointer to button handling subsystem for hardware button
     *          inputs on flight controller. Enables physical button control
     *          for mode changes, calibration, and emergency functions.
     * @hardware_specific Requires flight controller with button inputs
     * @safety Provides backup control method independent of RC systems
     */
    AP_Button *button_ptr;
#endif

#if AP_ICENGINE_ENABLED
    /**
     * @brief Internal Combustion Engine control subsystem
     * @details Complete parameter group for ICE engine management including
     *          starter control, throttle mapping, temperature monitoring,
     *          and engine health management for gas-powered aircraft.
     * @subsystem Includes starter, throttle, temperature, and health parameters
     * @power_plant Designed for fixed-wing gas engine applications
     * @requires Engine control hardware and appropriate sensors
     */
    AP_ICEngine ice_control;
#endif
    /** @} */

    /**
     * @name Advanced Control System Parameters
     * @brief Modern control interfaces and servo configuration
     * @{
     */

    /**
     * @brief RC input channel configuration for Plane-specific features
     * @details Comprehensive RC channel mapping and configuration system
     *          optimized for fixed-wing aircraft operations including
     *          flight mode switching, auxiliary functions, and control mixing.
     * @features Includes plane-specific channel mapping and mixing
     * @integration Handles standard and auxiliary RC channel functions
     * @compatibility Supports multiple RC protocols and transmitter types
     */
    RC_Channels_Plane rc_channels;
    
    /**
     * @brief Servo output channel configuration and management
     * @details Advanced servo channel control system providing precise
     *          output configuration, function mapping, and range adjustment
     *          for all vehicle control surfaces and auxiliary devices.
     * @capabilities PWM range configuration, function assignment, reversing
     * @hardware_support Supports standard PWM, OneShot, and DShot protocols
     * @flexibility Enables custom mixing and specialized control surface configurations
     */
    SRV_Channels servo_channels;
    /** @} */

#if HAL_SOARING_ENABLED
    /**
     * @name Autonomous Soaring Parameters
     * @brief Advanced thermal soaring and energy management system
     * @{
     */

    /**
     * @brief ArduSoar autonomous soaring controller
     * @details Complete parameter set for autonomous thermal soaring including
     *          thermal detection, energy management, ridge lift exploitation,
     *          and autonomous flight path optimization for extended endurance.
     * @autonomous Enables fully autonomous soaring flight with minimal intervention
     * @energy_management Optimizes flight path for maximum energy extraction
     * @advanced_feature Requires experience with soaring flight principles
     * @terrain_aware Integrates with terrain following for ridge soaring
     */
    SoaringController soaring_controller;
    /** @} */
#endif

    /**
     * @name VTOL and Tailsitter Configuration Parameters
     * @brief Vertical takeoff and landing aircraft special features
     * @{
     */

    /**
     * @brief Dual motor tailsitter rudder-to-differential thrust gain
     * @details Conversion gain for translating rudder control inputs into
     *          differential thrust commands for dual-motor tailsitter aircraft
     *          providing yaw control through thrust vectoring.
     * @range 0-100 percent
     * @units Percent thrust differential per rudder input
     * @default 0 (no differential thrust)
     * @vtol_specific Only applicable to dual-motor tailsitter configurations
     * @tuning Higher values increase yaw authority but may affect efficiency
     */
    AP_Int8 rudd_dt_gain;
    /** @} */

    /**
     * @name Manual Control Override Parameters
     * @brief Direct pilot control and safety override features
     * @{
     */

    /**
     * @brief Manual RC pass-through channel mask
     * @details Bitmask defining which RC channels bypass autopilot control
     *          and pass through directly to servo outputs for manual control
     *          authority in automated flight modes.
     * @range 0-0xFFFFFFFF (32-bit channel bitmask)
     * @units RC channel bitmask (bit per channel)
     * @default 0 (no pass-through channels)
     * @safety Enables direct pilot control override for critical situations
     * @manual_authority Provides immediate pilot intervention capability
     */
    AP_Int32 manual_rc_mask;
    /** @} */

    /**
     * @name Navigation Reference Parameters
     * @brief Home location and reference point management
     * @{
     */

    /**
     * @brief Home location reset altitude threshold
     * @details Minimum altitude change required to trigger automatic home
     *          location reset, preventing inadvertent home updates from
     *          minor altitude variations or GPS noise.
     * @range 0-127 meters
     * @units Meters altitude change
     * @default 0 (no automatic home reset)
     * @gps_stability Prevents home drift from GPS altitude variations
     * @reference_point Critical for RTL and failsafe navigation accuracy
     */
    AP_Int8 home_reset_threshold;
    /** @} */

    /**
     * @name Advanced Flight Behavior Options
     * @brief Extended flight control and operational features
     * @{
     */

    /**
     * @brief Flight behavior options bitmask
     * @details Comprehensive bitmask enabling advanced flight behaviors,
     *          experimental features, and specialized operational modes
     *          beyond standard flight mode capabilities.
     * @range 0-0xFFFFFFFF (32-bit feature bitmask)
     * @units Feature enable bitmask
     * @default 0 (standard behavior only)
     * @experimental Some options may be experimental or require testing
     * @advanced_users Requires understanding of enabled feature implications
     */
    AP_Int32 flight_options;
    /** @} */

    /**
     * @name Enhanced Takeoff Parameters
     * @brief Advanced takeoff sequence optimization
     * @{
     */

    /**
     * @brief Takeoff throttle acceleration counter
     * @details Number of consecutive acceleration samples required before
     *          takeoff throttle advancement, providing smooth and reliable
     *          takeoff power progression based on actual acceleration.
     * @range 1-50 samples
     * @units Acceleration sample count
     * @default 3 samples
     * @smooth_takeoff Prevents jerky throttle application during takeoff roll
     */
    AP_Int8 takeoff_throttle_accel_count;

    /**
     * @brief Takeoff sequence timeout limit
     * @details Maximum time allowed for takeoff sequence completion before
     *          automatic abort and safety measures. Prevents indefinite
     *          takeoff attempts that could lead to runway overrun.
     * @range 5-127 seconds
     * @units Seconds
     * @default 60 seconds
     * @runway_safety Prevents runway overrun from extended takeoff attempts
     * @abort_protection Triggers safety measures if takeoff fails to progress
     */
    AP_Int8 takeoff_timeout;
    /** @} */

    /**
     * @name Optional Hardware Subsystems
     * @brief Advanced hardware integration features
     * @{
     */

#if AP_LANDINGGEAR_ENABLED
    /**
     * @brief Retractable landing gear control system
     * @details Complete landing gear management including deployment,
     *          retraction, position sensing, and safety interlocks for
     *          aircraft equipped with retractable landing gear systems.
     * @hardware_specific Requires landing gear actuators and position sensors
     * @safety_features Includes gear position verification and safety locks
     * @aerodynamic Improves cruise efficiency through gear retraction
     */
    AP_LandingGear landing_gear;
#endif

#if AC_PRECLAND_ENABLED
    /**
     * @brief Precision landing system integration
     * @details Advanced precision landing capability using visual markers,
     *          rangefinders, or GPS RTK for centimeter-level landing accuracy
     *          in automated flight operations.
     * @precision Enables landing accuracy within centimeters of target
     * @sensors Supports multiple precision landing sensor technologies
     * @autonomous Reduces pilot workload for precision landing requirements
     * @applications Critical for cargo delivery and confined area operations
     */
    AC_PrecLand precland;
#endif
    /** @} */

    /**
     * @name Advanced Control Surface Configuration
     * @brief Crow flap and specialized control surface parameters
     * @{
     */

    /**
     * @brief Crow flap outer panel weight distribution
     * @details Weight factor for outer crow flap panels affecting
     *          control authority distribution and aerodynamic balance.
     *          Controls how much crow flap deflection is applied to
     *          outer wing panels relative to inner panels.
     * @range 0-100 percent
     * @units Percent weight
     * @default 100 (full outer panel authority)
     * @aerodynamics Affects roll authority and drag distribution
     * @advanced_feature Requires understanding of crow flap aerodynamics
     */
    AP_Int8 crow_flap_weight_outer;

    /**
     * @brief Crow flap inner panel weight distribution
     * @details Weight factor for inner crow flap panels affecting
     *          control authority distribution and center of drag placement.
     *          Balances crow flap effectiveness with aileron authority.
     * @range 0-100 percent  
     * @units Percent weight
     * @default 100 (full inner panel authority)
     * @stability Affects pitch trim changes during crow flap deployment
     * @mixing Requires careful coordination with aileron mixing
     */
    AP_Int8 crow_flap_weight_inner;

    /**
     * @brief Crow flap operational options
     * @details Bitmask controlling crow flap behavior modes including
     *          automatic deployment, progressive actuation, and coordination
     *          with other control surfaces during different flight phases.
     * @range 0-255 (8-bit option bitmask)
     * @units Option enable bitmask
     * @default 0 (standard crow flap operation)
     * @automatic Enables automatic crow flap deployment based on flight conditions
     * @coordination Controls interaction with flaps and spoilers
     */
    AP_Int8 crow_flap_options;

    /**
     * @brief Crow flap aileron matching compensation
     * @details Compensation factor for maintaining aileron effectiveness
     *          when crow flaps are deployed, preventing adverse roll
     *          coupling and maintaining predictable roll control.
     * @range 0-100 percent
     * @units Percent aileron compensation
     * @default 0 (no aileron compensation)
     * @roll_authority Maintains consistent roll response with crow flaps deployed  
     * @handling Prevents unexpected roll behavior during crow flap operation
     */
    AP_Int8 crow_flap_aileron_matching;
    /** @} */

    /**
     * @class FWD_BATT_CMP
     * @brief Forward throttle battery voltage compensation system
     * 
     * @details Intelligent throttle compensation system that adjusts throttle
     *          output based on battery voltage to maintain consistent power
     *          output as battery voltage decreases during flight, improving
     *          flight performance and range prediction accuracy.
     * 
     * @section batt_comp_operation Compensation Operation
     * The system monitors battery voltage and applies throttle scaling to:
     * - Maintain consistent thrust output as battery voltage drops
     * - Prevent unexpected power loss during critical flight phases
     * - Improve flight time estimation and fuel management
     * - Provide smooth power delivery throughout battery discharge cycle
     * 
     * @section batt_comp_safety Safety Considerations  
     * Battery compensation affects throttle response and should be:
     * - Tested thoroughly before operational deployment
     * - Configured with appropriate voltage limits
     * - Monitored for proper operation during flight
     * - Disabled if compensation behavior is unexpected
     * 
     * @warning Incorrect battery compensation settings can result in
     *          unexpected throttle behavior, power loss, or inability
     *          to maintain altitude. Test thoroughly in safe conditions.
     */
    class FWD_BATT_CMP {
    public:
        /**
         * @brief Update battery compensation scaling factors
         * @details Calculates current throttle compensation ratio based on
         *          measured battery voltage and configured voltage parameters.
         *          Called periodically to maintain accurate compensation.
         */
        void update();

        /**
         * @brief Apply compensation to throttle limit values
         * @param[in,out] min_throttle Minimum throttle limit to adjust
         * @param[in,out] max_throttle Maximum throttle limit to adjust
         * @details Adjusts throttle limits based on current battery voltage
         *          to maintain consistent power envelope throughout flight.
         */
        void apply_min_max(int8_t &min_throttle, int8_t &max_throttle) const;

        /**
         * @brief Apply compensation to throttle demand
         * @param[in] throttle Raw throttle demand (0.0-1.0)
         * @return Compensated throttle output accounting for battery voltage
         * @details Primary compensation function converting throttle demand
         *          to voltage-compensated output for consistent power delivery.
         */
        float apply_throttle(float throttle) const;

        /**
         * @brief Maximum expected battery voltage
         * @details Fully charged battery voltage used as compensation reference.
         *          Throttle scaling is minimal at this voltage level.
         * @range 10.0-60.0 volts
         * @units Volts
         * @default 16.8V (4S LiPo fully charged)
         */
        AP_Float batt_voltage_max;

        /**
         * @brief Minimum operational battery voltage  
         * @details Lowest battery voltage for normal operation. Below this
         *          voltage, maximum compensation is applied and low battery
         *          warnings should be triggered.
         * @range 8.0-50.0 volts
         * @units Volts  
         * @default 14.0V (4S LiPo minimum safe voltage)
         */
        AP_Float batt_voltage_min;

        /**
         * @brief Battery voltage compensation cutoff threshold
         * @details Voltage below which throttle compensation is disabled to
         *          prevent excessive throttle commands that could damage ESCs
         *          or motors during critically low battery conditions.
         * @range 6.0-40.0 volts
         * @units Volts
         * @default 12.0V (emergency cutoff voltage)
         */
        AP_Float batt_voltage_throttle_cutoff;

        /**
         * @brief Battery monitor instance index
         * @details Selects which battery monitor instance to use for voltage
         *          compensation calculations in multi-battery configurations.
         * @range 0-9 (battery monitor instance)
         * @units Battery monitor index
         * @default 0 (primary battery monitor)
         */
        AP_Int8  batt_idx;

    private:
        bool enabled;    ///< @brief Compensation system enable status
        float ratio;     ///< @brief Current voltage compensation ratio
    } fwd_batt_cmp;

    /**
     * @name Advanced Navigation and Guidance Systems  
     * @brief Offboard control and autonomous following capabilities
     * @{
     */

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    /**
     * @brief Guided mode yaw heading PID controller
     * @details PID controller for precise yaw heading control in guided flight
     *          mode, enabling accurate heading tracking for offboard control
     *          systems and companion computer navigation commands.
     * @pid_gains P=5000.0, I=0.0, D=0.0, FF=0.0, IMAX=10.0, FILT=5.0
     * @control_authority Provides smooth and accurate heading control
     * @offboard_integration Essential for companion computer navigation
     * @precision Enables precise heading holds and coordinated turns
     */
    AC_PID guidedHeading{5000.0,  0.0,   0.0, 0 ,  10.0,   5.0,  5.0 ,  5.0  , 0.0};
#endif

#if AP_SCRIPTING_ENABLED && AP_FOLLOW_ENABLED
    /**
     * @brief Autonomous follow-me system integration
     * @details Advanced follow-me capability enabling aircraft to autonomously
     *          follow moving targets such as ground vehicles, boats, or other
     *          aircraft while maintaining safe separation and formation flight.
     * @autonomous Enables fully autonomous target following
     * @scripting Integrates with Lua scripting for custom follow behaviors
     * @safety Includes collision avoidance and safe separation maintenance
     * @applications Search and rescue, surveillance, formation flight
     */
    AP_Follow follow;
#endif
    /** @} */

    /**
     * @name Enhanced Safety and Failsafe Parameters
     * @brief Advanced safety monitoring and emergency response systems
     * @{
     */

    /**
     * @brief Extended Kalman Filter failsafe threshold
     * @details EKF variance threshold that triggers navigation failsafe when
     *          position or velocity estimation becomes unreliable. Lower values
     *          provide earlier warning but may cause false alarms.
     * @range 0.1-10.0 variance units
     * @units EKF variance threshold
     * @default 0.8 variance units
     * @navigation_safety Critical for GPS failure detection and response
     * @tuning Balance between false alarms and adequate safety margins
     */
    AP_Float        fs_ekf_thresh;
    /** @} */

    /**
     * @name Return-to-Launch Behavior Parameters
     * @brief Enhanced RTL navigation and safety features
     * @{
     */

    /**
     * @brief Minimum initial climb altitude for RTL
     * @details Minimum altitude gain required at RTL initiation before
     *          navigating toward home location, ensuring obstacle clearance
     *          and providing consistent RTL behavior regardless of starting altitude.
     * @range 0-1000 meters  
     * @units Meters above starting altitude
     * @default 0 (no minimum climb requirement)
     * @obstacle_clearance Ensures safe altitude before horizontal navigation
     * @consistency Provides predictable RTL behavior from any starting altitude
     */
    AP_Int16        rtl_climb_min;
    /** @} */

    /**
     * @name Manual Control Enhancement Parameters
     * @brief Advanced pilot control responsiveness and feel
     * @{
     */

    /**
     * @brief Manual roll control exponential curve
     * @details Exponential response curve for manual roll control input,
     *          providing more precise control near center stick while
     *          maintaining full authority at stick extremes.
     * @range 0-100 percent exponential
     * @units Percent exponential response  
     * @default 0 (linear response)
     * @control_feel Improves pilot control precision and comfort
     * @sensitivity Reduces over-controlling in calm conditions
     */
    AP_Int8         man_expo_roll;

    /**
     * @brief Manual pitch control exponential curve
     * @details Exponential response curve for manual pitch control input,
     *          enabling precise altitude and attitude control while preserving
     *          full control authority for aggressive maneuvering.
     * @range 0-100 percent exponential
     * @units Percent exponential response
     * @default 0 (linear response)  
     * @altitude_control Improves precision for altitude maintenance
     * @landing_performance Enhances approach and landing control feel
     */
    AP_Int8         man_expo_pitch;

    /**
     * @brief Manual rudder control exponential curve
     * @details Exponential response curve for manual rudder control input,
     *          providing smooth and precise yaw control for coordinated
     *          flight and crosswind landing techniques.
     * @range 0-100 percent exponential
     * @units Percent exponential response
     * @default 0 (linear response)
     * @coordination Improves coordinated turn execution
     * @crosswind_landing Enhances crosswind approach and landing capability
     */
    AP_Int8         man_expo_rudder;
    /** @} */

    /**
     * @name Advanced Motor and ESC Configuration
     * @brief High-performance motor control protocols and timing
     * @{
     */

    /**
     * @brief OneShot ESC protocol channel mask
     * @details Bitmask defining which output channels use OneShot125 ESC
     *          protocol for reduced latency and improved motor response,
     *          critical for high-performance aerobatic and racing applications.
     * @range 0-0xFFFFFFFF (32-bit channel bitmask)
     * @units Output channel bitmask
     * @default 0 (standard PWM protocol)
     * @performance Reduces servo update latency for improved response
     * @compatibility Requires OneShot-compatible electronic speed controllers
     */
    AP_Int32        oneshot_mask;
    /** @} */

    /**
     * @name Automatic Tuning Configuration
     * @brief Intelligent flight control system optimization
     * @{
     */

    /**
     * @brief Automatic tuning axis selection bitmask
     * @details Bitmask selecting which control axes are included in automatic
     *          tuning procedures, allowing selective optimization of roll,
     *          pitch, and yaw control loops based on aircraft characteristics.
     * @range 0-7 (3-bit axis bitmask: bit 0=roll, bit 1=pitch, bit 2=yaw)
     * @units Control axis bitmask
     * @default 7 (all axes enabled)
     * @intelligent_tuning Enables automated PID gain optimization
     * @safety Allows conservative tuning by excluding problematic axes
     */
    AP_Int8         axis_bitmask;
    /** @} */

    /**
     * @name Advanced Sensor Configuration
     * @brief Specialized sensor integration and optimization
     * @{
     */

#if AP_RANGEFINDER_ENABLED
    /**
     * @brief Rangefinder orientation for precision landing
     * @details Specifies the physical orientation of rangefinder sensor used
     *          for precision landing operations, ensuring accurate altitude
     *          measurement relative to landing surface orientation.
     * @range 0-45 (orientation enumeration values)
     * @units Sensor orientation enum
     * @default 25 (ROTATION_PITCH_270 - downward facing)
     * @precision_landing Critical for accurate ground proximity detection
     * @sensor_mounting Must match actual sensor installation orientation
     * @applications Automated landing, terrain following, obstacle avoidance
     */
    AP_Int8 rangefinder_land_orient;
#endif
    /** @} */

    /**
     * @name Aircraft System Identification
     * @brief Advanced system identification and performance analysis
     * @{
     */

#if AP_PLANE_SYSTEMID_ENABLED
    /**
     * @brief Aircraft system identification subsystem
     * @details Advanced system identification framework for automated aircraft
     *          parameter estimation, performance characterization, and control
     *          system optimization through flight test data analysis.
     * @system_identification Provides automated aircraft modeling capabilities
     * @performance_analysis Enables data-driven performance optimization
     * @control_tuning Supports automated control system parameter estimation
     * @flight_testing Essential tool for aircraft certification and validation
     * @advanced_feature Requires understanding of system identification principles
     */
    AP_SystemID systemid;
#endif
    /** @} */
};

/**
 * @brief ArduPlane parameter metadata array for AP_Param integration
 * @details External declaration of the parameter information array containing
 *          metadata for all ArduPlane parameters including data types, storage
 *          locations, default values, and validation ranges. This array enables
 *          automatic parameter loading, saving, and ground control station
 *          integration through the AP_Param parameter management system.
 * 
 * @param_metadata Defines parameter structure for automatic processing
 * @gcs_integration Enables ground control station parameter access
 * @storage_management Provides persistent parameter storage configuration
 * @validation_framework Includes range checking and parameter validation rules
 * 
 * @note Implementation is located in Parameters.cpp with complete parameter
 *       definitions including grouping, naming, and validation constraints.
 * 
 * @see Parameters.cpp for parameter metadata implementation
 * @see AP_Param library for parameter management system architecture
 */
extern const AP_Param::Info var_info[];
