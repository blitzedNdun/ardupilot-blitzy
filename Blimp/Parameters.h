/**
 * @file Parameters.h
 * @brief ArduPilot Blimp Parameter Definitions and Configuration
 * 
 * @details This header defines all configurable parameters for the ArduPilot Blimp
 *          vehicle type, including flight control, navigation, safety systems, and
 *          airship-specific parameters. Parameters are organized into logical groups
 *          with comprehensive documentation including safety ranges, units, and
 *          operational implications.
 * 
 * @warning Incorrect parameter configuration can result in vehicle instability,
 *          loss of control, or crash. Always verify parameter ranges and test
 *          configuration changes in a safe environment before operational use.
 * 
 * @note Parameter changes may require reboot to take effect. Critical safety
 *       parameters are subject to pre-arm checks and may prevent arming if
 *       configured outside safe operational ranges.
 * 
 * @see Blimp Parameter Reference: https://ardupilot.org/blimp/docs/parameters.html
 * @see Parameter Migration Guide: https://ardupilot.org/dev/docs/code-overview-adding-a-new-parameter.html
 * 
 * @version 1.0
 * @since ArduPilot 4.3
 */

#pragma once

#define AP_PARAM_VEHICLE_NAME blimp

#include <AP_Common/AP_Common.h>
#include "RC_Channel_Blimp.h"
#include <SRV_Channel/SRV_Channel.h>

/**
 * @brief Global parameter class for ArduPilot Blimp vehicle configuration
 * 
 * @details This class contains all primary parameters for blimp flight control,
 *          including throttle control, failsafe configuration, flight modes,
 *          position control limits, and airship-specific parameters.
 *          
 *          Parameters are stored in EEPROM with checksums for persistence across
 *          power cycles. The parameter system supports versioning for migration
 *          compatibility during firmware updates.
 * 
 * @warning Parameter modifications during flight can cause instability or loss
 *          of control. Most parameter changes should only be made while disarmed.
 */
class Parameters
{
public:
    /**
     * @brief Parameter layout format version for compatibility management
     * 
     * @details The version of the parameter layout as described by the parameter enum.
     *          This version number ensures compatibility between firmware versions and
     *          prevents parameter corruption during updates.
     * 
     *          When changing the parameter enum in an incompatible fashion, this
     *          value should be incremented by one. The increment will prevent old
     *          parameters from being used incorrectly by newer firmware code.
     * 
     * @note Version History:
     *       - Version 1: Initial blimp parameter layout (ArduPilot 4.3+)
     * 
     * @warning Firmware downgrade may not be possible if parameter format version
     *          has been incremented. Always backup parameters before firmware updates.
     * 
     * @see Parameter Migration: Tools/scripts/param_conversion/
     */
    static const uint16_t        k_format_version = 1;

    /**
     * @brief Parameter identity enumeration for EEPROM storage mapping
     * 
     * @details The enumeration defined here is used to ensure that every parameter
     *          or parameter group has a unique ID number. This number is used by
     *          AP_Param to store and locate parameters in EEPROM with persistent
     *          addressing across firmware versions.
     * 
     *          Parameter ID Assignment Rules:
     *          - Entries without explicit numbers are assigned sequentially
     *          - Related variables should be grouped together in ranges
     *          - Groups should be placed in numerical order
     *          - Never reuse or change existing parameter IDs
     * 
     * @warning CRITICAL: Care must be taken when editing this enumeration as the
     *          AP_Param load/save code depends on these values to identify
     *          variables saved in EEPROM. Changing parameter IDs will cause
     *          loss of stored parameter values and potential flight instability.
     * 
     * @note Parameter ID Ranges:
     *       0-49:    Core system parameters and libraries
     *       50-89:   Flight control and vehicle-specific parameters  
     *       90-109:  Motor control and safety systems
     *       110-159: Communication and telemetry parameters
     *       160-199: Navigation and mission parameters
     *       200-219: Flight modes and mode-related parameters
     *       220-255: Miscellaneous and logging parameters
     * 
     * @see AP_Param::load() for parameter loading mechanism
     * @see AP_Param::save() for parameter storage mechanism
     */
    //
    enum {
        // Layout version number, always key zero.
        //
        k_param_format_version = 0,
        k_param_ins,                            // libraries/AP_InertialSensor variables
        k_param_NavEKF2,
        k_param_g2, // 2nd block of parameters
        k_param_NavEKF3,
        k_param_can_mgr,
        k_param_osd,

        // simulation
        k_param_sitl = 10,

        // barometer object (needed for SITL)
        k_param_barometer,

        // scheduler object (for debugging)
        k_param_scheduler,

        // BoardConfig object
        k_param_BoardConfig,

        // GPS object
        k_param_gps,

        // Parachute object
        k_param_parachute,

        // Landing gear object
        k_param_landinggear,

        // Input Management object
        k_param_input_manager,

        // Misc
        k_param_gps_hdop_good,
        k_param_battery,
        k_param_poshold_brake_rate,
        k_param_poshold_brake_angle_max,
        k_param_pilot_accel_z,
        k_param_fs_ekf_thresh,
        k_param_terrain,
        k_param_throttle_deadzone,
        k_param_log_bitmask,
        k_param_throttle_filt,
        k_param_throttle_behavior,
        k_param_pilot_takeoff_alt, //unused

        // AP_ADSB Library
        k_param_adsb,
        k_param_notify,

        //PID Controllers
        k_param_pid_vel_xy = 32,
        k_param_pid_vel_z,
        k_param_pid_vel_yaw,
        k_param_pid_pos_xy,
        k_param_pid_pos_z,
        k_param_pid_pos_yaw,

        //Position & Velocity controller params
        k_param_max_vel_xy = 50,
        k_param_max_vel_z,
        k_param_max_vel_yaw,
        k_param_max_pos_xy,
        k_param_max_pos_z,
        k_param_max_pos_yaw,
        k_param_simple_mode,
        k_param_dis_mask,
        k_param_pid_dz,

        //
        // 90: misc2
        //
        k_param_motors = 90,
        k_param_disarm_delay,
        k_param_fs_crash_check,
        k_param_throw_motor_start,
        k_param_rtl_alt_type,
        k_param_avoid,
        k_param_avoidance_adsb,

        // 97: RSSI
        k_param_rssi = 97,

        // 110: Telemetry control
        //
        k_param_gcs0_unused = 110,        // unused in ArduPilot-4.7
        k_param_gcs1_unused,              // unused in ArduPilot-4.7
        k_param_sysid_this_mav_old,
        k_param_sysid_my_gcs_old,
        k_param_telem_delay_old,          // used for conversion in ArduPilot-4.7
        k_param_gcs2_unused,              // unused in ArduPilot-4.7
        k_param_serial_manager_old,
        k_param_gcs3_unused,              // unused in ArduPilot-4.7
        k_param_gcs_pid_mask,
        k_param_gcs4_unused,              // unused in ArduPilot-4.7
        k_param_gcs5_unused,              // unused in ArduPilot-4.7
        k_param_gcs6_unused,              // unused in ArduPilot-4.7

        //
        // 135 : reserved for Solo until features merged with master
        //
        k_param_rtl_speed_cms = 135,
        k_param_fs_batt_curr_rtl,
        k_param_rtl_cone_slope, // 137

        //
        // 140: Sensor parameters
        //
        k_param_compass,
        k_param_frame_type, //unused
        k_param_ahrs, // AHRS group // 159

        //
        // 160: Navigation parameters
        //
        k_param_rtl_altitude = 160,
        k_param_rtl_loiter_time,
        k_param_rtl_alt_final,


        //
        // Camera and mount parameters
        //
        k_param_camera = 165,
        k_param_camera_mount,

        //
        // 170: Radio settings
        //
        k_param_failsafe_throttle = 170,
        k_param_failsafe_throttle_value,
        k_param_radio_tuning, // unused
        k_param_rc_speed = 192,
        k_param_failsafe_gcs,
        k_param_rcmap, // 199

        //
        // 200: flight modes
        //
        k_param_flight_mode1 = 200,
        k_param_flight_mode2,
        k_param_flight_mode3,
        k_param_flight_mode4,
        k_param_flight_mode5,
        k_param_flight_mode6,
        k_param_flight_mode_chan,
        k_param_initial_mode,

        //
        // 220: Misc
        //
        k_param_fs_ekf_action = 220,
        k_param_arming,

        k_param_logger = 253, // 253 - Logging Group

        k_param_vehicle = 257, // vehicle common block of parameters
        k_param__gcs = 258,

        // the k_param_* space is 9-bits in size
    };

    /**
     * @brief Parameter format version stored in EEPROM
     * @details Internal parameter layout version for migration compatibility
     * @range 1-65535
     * @units none
     * @readonly
     */
    AP_Int16        format_version;

    /**
     * @brief Throttle command smoothing filter time constant
     * @details Low-pass filter applied to throttle commands to reduce rapid changes
     *          that could cause blimp instability or envelope stress. Lower values
     *          provide more responsive control but may cause oscillation.
     * @range 0.0-2.0 seconds
     * @default 0.2
     * @units seconds
     * @increment 0.01
     * @warning Values below 0.1 may cause throttle oscillation and envelope stress
     * @see PILOT_ACCEL_Z for related vertical acceleration limits
     */
    AP_Float        throttle_filt;
    
    /**
     * @brief Throttle behavior configuration for different flight modes
     * @details Controls how throttle stick input is interpreted in various flight modes:
     *          0 = Maintain current altitude when stick centered
     *          1 = Continuous climb/descent based on stick position
     * @range 0-1
     * @default 0
     * @units none
     * @values 0:Hold altitude, 1:Continuous climb/descent
     * @warning Mode 1 requires constant pilot attention to maintain altitude
     */
    AP_Int16        throttle_behavior;

    /**
     * @brief Ground Control Station communication failsafe behavior
     * @details Action taken when GCS heartbeat is lost for FS_GCS_TIMEOUT seconds:
     *          0 = Disabled (no action taken)
     *          1 = Return to Launch (RTL)
     *          2 = LAND mode
     *          3 = SmartRTL or RTL if SmartRTL not available
     * @range 0-3
     * @default 0
     * @units none
     * @values 0:Disabled, 1:RTL, 2:Land, 3:SmartRTL
     * @warning Disabling GCS failsafe removes critical safety protection
     * @see FS_GCS_TIMEOUT for timeout configuration
     */
    AP_Int8         failsafe_gcs;
    
    /**
     * @brief GPS horizontal dilution of precision threshold for good position
     * @details GPS HDOP value at or below this threshold represents acceptable
     *          position accuracy for navigation. Higher values indicate less precise
     *          positioning that may affect flight stability and navigation accuracy.
     * @range 100-2000 (represents 1.0-20.0 HDOP)
     * @default 200 (2.0 HDOP)
     * @units centimeters * 100
     * @increment 10
     * @warning HDOP > 2.0 may cause position drift and navigation errors
     * @see EKF_CHECK_THRESH for EKF health monitoring
     */
    AP_Int16        gps_hdop_good;

    /**
     * @name Throttle Control Parameters
     * @brief Parameters controlling throttle input processing and failsafe behavior
     * @{
     */
    
    /**
     * @brief RC throttle failsafe detection method
     * @details Controls how throttle failsafe is triggered:
     *          0 = Disabled (no throttle failsafe)
     *          1 = Enabled - use FS_THR_VALUE as trigger threshold
     *          2 = Enabled - use radio loss detection
     * @range 0-2
     * @default 1
     * @units none
     * @values 0:Disabled, 1:Use threshold, 2:Radio loss
     * @warning Disabling throttle failsafe removes critical safety protection
     * @see FS_THR_VALUE for threshold configuration
     */
    AP_Int8         failsafe_throttle;
    
    /**
     * @brief Throttle PWM value triggering failsafe condition
     * @details RC throttle PWM value below which throttle failsafe is triggered.
     *          Should be set approximately 50-100 PWM below normal minimum throttle.
     *          Prevents false triggering due to RC noise while ensuring reliable
     *          failsafe activation on true signal loss.
     * @range 900-2000 microseconds
     * @default 975
     * @units microseconds (PWM)
     * @increment 1
     * @warning Set too low: false failsafe triggers; too high: delayed response
     * @see RC_OPTIONS for RC input configuration
     */
    AP_Int16        failsafe_throttle_value;
    
    /**
     * @brief Throttle stick deadzone for neutral detection
     * @details PWM range around throttle center (1500µs) where input is considered
     *          neutral. Prevents small stick movements from causing unwanted altitude
     *          changes in altitude hold modes. Larger values provide more stable
     *          hover but reduce control precision.
     * @range 0-300 microseconds
     * @default 100
     * @units microseconds (PWM)
     * @increment 1
     * @warning Large deadzone reduces control precision; zero deadzone may cause drift
     * @see THR_FILT for throttle command filtering
     */
    AP_Int16        throttle_deadzone;
    
    /** @} */

    /**
     * @name Flight Mode Configuration
     * @brief Parameters defining available flight modes and mode switching behavior
     * @{
     */
    
    /**
     * @brief Flight mode for RC mode switch position 1
     * @details Defines which flight mode is selected when the mode switch is in
     *          position 1. Each flight mode provides different levels of pilot
     *          control and automation for blimp operations.
     * @range 0-255
     * @default 0 (Manual)
     * @units none
     * @values 0:Manual, 1:Velocity, 2:Loiter, 3:Land, 4:RTL, 5:PosHold
     * @see Mode reference: https://ardupilot.org/blimp/docs/flight-modes.html
     */
    AP_Int8         flight_mode1;
    
    /**
     * @brief Flight mode for RC mode switch position 2
     * @copydetails flight_mode1
     */
    AP_Int8         flight_mode2;
    
    /**
     * @brief Flight mode for RC mode switch position 3
     * @copydetails flight_mode1
     */
    AP_Int8         flight_mode3;
    
    /**
     * @brief Flight mode for RC mode switch position 4
     * @copydetails flight_mode1
     */
    AP_Int8         flight_mode4;
    
    /**
     * @brief Flight mode for RC mode switch position 5
     * @copydetails flight_mode1
     */
    AP_Int8         flight_mode5;
    
    /**
     * @brief Flight mode for RC mode switch position 6
     * @copydetails flight_mode1
     */
    AP_Int8         flight_mode6;
    
    /**
     * @brief RC channel used for flight mode switching
     * @details Specifies which RC input channel (1-16) is used for flight mode
     *          selection. Channel 5 is typically used for mode switching on most
     *          RC transmitters. Channel must be configured as a 6-position switch
     *          for access to all flight modes.
     * @range 1-16
     * @default 5
     * @units none
     * @increment 1
     * @warning Incorrect channel assignment may prevent mode switching
     * @see RC calibration: https://ardupilot.org/blimp/docs/common-radio-control-calibration.html
     */
    AP_Int8         flight_mode_chan;
    
    /**
     * @brief Flight mode used at startup and after failsafe recovery
     * @details Defines the default flight mode entered at system startup and
     *          after certain failsafe conditions are resolved. Should be set to
     *          a safe, predictable mode that does not require GPS or complex
     *          navigation systems.
     * @range 0-255
     * @default 0 (Manual)
     * @units none
     * @values 0:Manual, 1:Velocity, 2:Loiter, 3:Land, 4:RTL, 5:PosHold
     * @warning GPS-dependent modes may prevent startup if GPS is not available
     * @see Failsafe documentation for mode-specific recovery behavior
     */
    AP_Int8         initial_mode;
    
    /** @} */

    /**
     * @name System Configuration and Safety Parameters
     * @brief Miscellaneous parameters for logging, safety systems, and diagnostics
     * @{
     */
    
    /**
     * @brief Data logging message selection bitmask
     * @details Bitmask selecting which data messages are logged to SD card or DataFlash.
     *          Each bit enables/disables logging of specific message types:
     *          Bit 0: Attitude, Bit 1: GPS, Bit 2: Performance, Bit 3: Control Tuning,
     *          Bit 4: Navigation, Bit 5: RC, Bit 6: IMU, Bit 7: Motors, etc.
     * @range 0-2147483647
     * @default 830 (default message set)
     * @units bitmask
     * @bitmask 0:ATTITUDE_FAST, 1:ATTITUDE_MED, 2:GPS, 3:PM, 4:CTUN, 5:NTUN, 6:RCIN, 7:IMU, 8:CMD, 9:CURRENT, 10:RCOUT, 11:OPTFLOW, 12:PID, 13:COMPASS, 14:INAV, 15:CAMERA
     * @warning Extensive logging may impact performance and fill storage quickly
     * @see Log analysis: https://ardupilot.org/blimp/docs/common-logs.html
     */
    AP_Int32        log_bitmask;
    
    /**
     * @brief Auto-disarm delay after landing detection
     * @details Seconds to wait after landing detection before automatically disarming
     *          motors. Prevents accidental re-engagement while allowing time for
     *          manual control. Set to 0 to disable auto-disarm.
     * @range 0-127 seconds
     * @default 10
     * @units seconds
     * @increment 1
     * @warning Zero delay may leave motors armed indefinitely; excessive delay may drain battery
     * @see LAND_DETECT for landing detection configuration
     */
    AP_Int8         disarm_delay;

    /**
     * @brief Extended Kalman Filter failsafe action
     * @details Action taken when EKF health check fails (position/velocity variance
     *          exceeds threshold):
     *          0 = Report only (no action)
     *          1 = Altitude hold mode
     *          2 = Land mode immediately
     * @range 0-2
     * @default 1
     * @units none
     * @values 0:Report only, 1:AltHold, 2:Land
     * @warning Disabling EKF failsafe removes critical navigation safety protection
     * @see FS_EKF_THRESH for threshold configuration
     */
    AP_Int8         fs_ekf_action;
    
    /**
     * @brief Crash detection and response system enable
     * @details Enables automatic detection of crash conditions based on accelerometer
     *          data and attitude errors. When crash is detected, motors are
     *          automatically disarmed to prevent damage and improve safety.
     * @range 0-1
     * @default 1 (enabled)
     * @units none
     * @values 0:Disabled, 1:Enabled
     * @warning Disabling crash detection may allow continued operation after impact
     * @see Crash detection tuning parameters in libraries/AC_AttitudeControl/
     */
    AP_Int8         fs_crash_check;
    
    /**
     * @brief EKF variance threshold for failsafe trigger
     * @details Maximum allowed position or velocity variance before EKF failsafe
     *          is triggered. Lower values provide earlier fault detection but may
     *          cause false triggers. Higher values delay fault detection but
     *          reduce false positives.
     * @range 0.01-1.0
     * @default 0.8
     * @units dimensionless variance
     * @increment 0.01
     * @warning Too low: false failsafe triggers; too high: delayed fault detection
     * @see FS_EKF_ACTION for failsafe response configuration
     */
    AP_Float        fs_ekf_thresh;
    
    /**
     * @brief GCS PID tuning message bitmask
     * @details Bitmask selecting which PID controller gains are sent to ground
     *          control station for real-time tuning display. Each bit enables
     *          transmission of specific controller data.
     * @range 0-65535
     * @default 0 (disabled)
     * @units bitmask
     * @warning Extensive PID messaging may impact telemetry bandwidth
     * @see PID tuning: https://ardupilot.org/blimp/docs/tuning.html
     */
    AP_Int16        gcs_pid_mask;
    
    /** @} */

    /**
     * @name Flight Envelope and Control Limits
     * @brief Parameters defining maximum velocities and position limits for safe blimp operation
     * @{
     */
    
    /**
     * @brief Maximum horizontal velocity in autonomous modes
     * @details Maximum allowed velocity in X-Y plane during autonomous flight modes.
     *          Limits wind penetration capability and helps prevent envelope stress
     *          during aggressive maneuvers. Should be set considering blimp's
     *          structural limits and buoyancy characteristics.
     * @range 0.1-20.0 m/s
     * @default 2.0
     * @units meters/second
     * @increment 0.1
     * @warning Excessive velocity may cause envelope damage or loss of control
     * @see Wind resistance capabilities and structural limits in vehicle documentation
     */
    AP_Float        max_vel_xy;
    
    /**
     * @brief Maximum vertical velocity (climb/descent rate)
     * @details Maximum allowed vertical velocity for autonomous flight modes.
     *          Prevents rapid altitude changes that could stress the envelope
     *          or cause buoyancy control issues. Critical for blimp safety
     *          due to pressure differential effects.
     * @range 0.1-10.0 m/s
     * @default 1.0
     * @units meters/second
     * @increment 0.1
     * @warning High climb rates may cause envelope over-pressure; high descent rates may cause collapse
     * @see Buoyancy control system documentation
     */
    AP_Float        max_vel_z;
    
    /**
     * @brief Maximum yaw rotation rate
     * @details Maximum angular velocity around vertical axis during autonomous flight.
     *          Prevents rapid rotation that could cause envelope stress or
     *          passenger discomfort. Should account for blimp's moment of inertia
     *          and control authority limitations.
     * @range 5.0-360.0 degrees/second
     * @default 45.0
     * @units degrees/second
     * @increment 1.0
     * @warning Excessive yaw rates may cause structural stress or control saturation
     * @see Angular rate limits in attitude controller configuration
     */
    AP_Float        max_vel_yaw;
    
    /**
     * @brief Maximum horizontal position error before correction
     * @details Maximum allowed horizontal position deviation from target before
     *          aggressive correction is applied. Larger values provide smoother
     *          flight but reduced precision. Smaller values increase precision
     *          but may cause oscillation in windy conditions.
     * @range 0.5-100.0 meters
     * @default 5.0
     * @units meters
     * @increment 0.1
     * @warning Small values may cause oscillation; large values reduce position accuracy
     * @see Position controller tuning parameters
     */
    AP_Float        max_pos_xy;
    
    /**
     * @brief Maximum altitude error before correction
     * @details Maximum allowed vertical position deviation from target altitude
     *          before correction is applied. Critical for blimp operations due
     *          to buoyancy effects and pressure changes with altitude.
     * @range 0.5-50.0 meters
     * @default 2.0
     * @units meters
     * @increment 0.1
     * @warning Large altitude errors may cause buoyancy control issues
     * @see Altitude controller and buoyancy compensation settings
     */
    AP_Float        max_pos_z;
    
    /**
     * @brief Maximum heading error before correction
     * @details Maximum allowed heading deviation from target before aggressive
     *          yaw correction is applied. Balances heading accuracy with smooth
     *          flight characteristics and passenger comfort.
     * @range 1.0-180.0 degrees
     * @default 10.0
     * @units degrees
     * @increment 0.1
     * @warning Small values may cause hunting; large values reduce heading accuracy
     * @see Yaw controller tuning and compass calibration
     */
    AP_Float        max_pos_yaw;

    /**
     * @brief Simple flight mode enable flag
     * @details Enables simplified flight control where pilot input is relative to
     *          vehicle's initial heading rather than current heading. Useful for
     *          novice pilots but may be confusing when vehicle has rotated significantly.
     * @range 0-1
     * @default 0 (disabled)
     * @units none
     * @values 0:Disabled, 1:Enabled
     * @warning Simple mode may be disorienting after significant rotation
     * @see Flight mode documentation for detailed behavior description
     */
    AP_Int8         simple_mode;
    
    /**
     * @brief Motor output disable bitmask
     * @details Bitmask to disable individual motor outputs for testing or
     *          emergency situations. Each bit corresponds to a motor output
     *          channel. Should only be used for ground testing or emergency
     *          procedures.
     * @range 0-65535
     * @default 0 (all motors enabled)
     * @units bitmask
     * @warning Disabling motors will affect flight control and may cause instability
     * @see Motor test procedures and safety protocols
     */
    AP_Int16        dis_mask;
    
    /**
     * @brief PID controller deadzone threshold
     * @details Minimum error value below which PID controllers do not respond.
     *          Prevents small oscillations around setpoint but may reduce precision.
     *          Applied to position and attitude controllers.
     * @range 0.0-1.0
     * @default 0.02
     * @units varies by controller (meters, degrees, etc.)
     * @increment 0.01
     * @warning Large deadzone reduces precision; zero deadzone may cause oscillation
     * @see Individual PID controller tuning parameters
     */
    AP_Float        pid_dz;
    
    /** @} */

    /**
     * @brief Return-to-Launch altitude behavior
     * @details Defines how RTL altitude is determined:
     *          0 = Return to launch position altitude
     *          1 = Return to current altitude if higher than launch
     *          2 = Return to RTL_ALT parameter altitude
     * @range 0-2
     * @default 0
     * @units none
     * @values 0:Launch altitude, 1:Current if higher, 2:Fixed RTL_ALT
     * @warning Incorrect altitude behavior may cause terrain collision or excessive climb
     * @see RTL_ALT, RTL_ALT_FINAL for altitude configuration
     */
    AP_Int8         rtl_alt_type;

    /**
     * @brief RC servo output refresh rate for fast channels
     * @details Update frequency in Hz for RC output channels that support high-rate
     *          operation (typically channels 1-8). Higher rates provide better servo
     *          response but increase CPU load and may cause servo heating.
     * @range 50-400 Hz
     * @default 50
     * @units Hertz
     * @increment 1
     * @warning Rates above 100Hz may cause servo overheating; rates below 50Hz may reduce control precision
     * @see Servo specifications for maximum supported update rates
     */
    AP_Int16        rc_speed;

    // Note: keep initializers here in the same order as they are declared
    // above.
    Parameters()
    {
    }
};

/**
 * @brief Extended parameter group to overcome 256-parameter limit
 * 
 * @details Secondary parameter block containing additional parameters that exceed
 *          the 256-parameter limit of the primary Parameters class. These parameters
 *          provide extended functionality for advanced blimp operations, including
 *          pilot interface enhancements, navigation improvements, and additional
 *          safety systems.
 * 
 * @note Parameters in this group use a separate parameter ID space and are
 *       stored with a "G2_" prefix in ground control stations.
 * 
 * @warning Parameter migration between primary and G2 groups requires careful
 *          attention to parameter ID management and user notification.
 * 
 * @see Parameters class for primary parameter definitions
 * @see AP_Param::GroupInfo for parameter group implementation details
 */
class ParametersG2
{
public:
    ParametersG2(void);

    /**
     * @brief Parameter metadata array for AP_Param system
     * @details Static array containing parameter information for automatic
     *          parameter loading, saving, and ground control station integration.
     * @see AP_Param::GroupInfo for structure definition
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Minimum altitude for waypoint navigation during takeoff
     * @details Altitude above launch point at which autonomous waypoint navigation
     *          can begin during takeoff sequence. Prevents ground proximity issues
     *          and ensures adequate clearance for navigation maneuvers.
     * @range 0.0-100.0 meters
     * @default 0.0
     * @units meters
     * @increment 0.1
     * @warning Zero altitude may allow premature navigation near ground obstacles
     * @see Takeoff sequence and obstacle avoidance configuration
     */
    AP_Float wp_navalt_min;

    /**
     * @brief Developer testing and debugging options bitmask
     * @details Bitmask enabling various developer features for testing and debugging.
     *          Should only be used by experienced developers as these options may
     *          affect flight safety and normal operation.
     * @range 0-2147483647
     * @default 0 (all options disabled)
     * @units bitmask
     * @warning Developer options may compromise flight safety and should not be used operationally
     * @see Developer documentation for specific option definitions
     */
    AP_Int32 dev_options;

    /**
     * @brief Acro mode yaw exponential control response
     * @details Exponential curve applied to yaw stick input in acro mode.
     *          0 = Linear response, 1 = Full exponential response.
     *          Higher values provide gentler control around center stick
     *          with more aggressive response at full deflection.
     * @range 0.0-1.0
     * @default 0.0
     * @units none
     * @increment 0.01
     * @warning High exponential values may make precise control difficult
     * @see Acro mode tuning and pilot training requirements
     */
    AP_Float acro_y_expo;

    /**
     * @brief Vehicle frame class identifier
     * @details Specifies the type of blimp frame configuration:
     *          0 = Undefined/Generic
     *          1 = Indoor blimp (small, low power)
     *          2 = Outdoor blimp (large, weather resistant)
     * @range 0-2
     * @default 0
     * @units none
     * @values 0:Undefined, 1:Indoor, 2:Outdoor
     * @warning Frame class affects safety limits and control parameters
     * @see Frame-specific configuration guidelines
     */
    AP_Int8 frame_class;

    /**
     * @brief RC input channel configuration and management
     * @details Object managing all RC input channels including stick mapping,
     *          auxiliary switches, and failsafe behavior. Provides blimp-specific
     *          RC channel handling with appropriate scaling and deadband settings.
     * @see RC_Channel_Blimp.h for detailed channel configuration
     * @see RC calibration documentation for setup procedures
     */
    RC_Channels_Blimp rc_channels;

    /**
     * @brief Servo output channel configuration and control
     * @details Object managing servo/motor output channels including PWM ranges,
     *          output functions, trim values, and failsafe positions. Critical
     *          for proper actuator control and safety.
     * @see SRV_Channel library documentation
     * @see Motor/servo configuration and testing procedures
     */
    SRV_Channels servo_channels;

    /**
     * @brief Pilot descent velocity limit in guided modes
     * @details Maximum descent velocity that pilot can command through altitude
     *          control inputs in guided flight modes. Complements existing
     *          climb rate limits with separate descent control.
     * @range 10-1000 cm/s
     * @default 100
     * @units centimeters/second
     * @increment 10
     * @warning Excessive descent rates may cause envelope pressure issues
     * @see MAX_VEL_Z for climb rate limits and buoyancy considerations
     */
    AP_Int16    pilot_speed_dn;

    /**
     * @brief Final approach altitude for autonomous landing
     * @details Altitude above ground at which landing sequence transitions to
     *          final descent phase with reduced horizontal positioning corrections.
     *          Critical for safe landing in varying wind conditions.
     * @range 0-1000 cm
     * @default 200
     * @units centimeters
     * @increment 10
     * @warning Too low: insufficient time for corrections; too high: extended vulnerable phase
     * @see Landing sequence documentation and wind handling procedures
     */
    AP_Int16 land_alt_low;

    /**
     * @brief High vibration failsafe enable/disable
     * @details Enables failsafe response when excessive vibration is detected
     *          that could indicate structural failure or severe turbulence.
     *          Monitors accelerometer data for vibration patterns that may
     *          compromise flight safety.
     * @range 0-1
     * @default 1 (enabled)
     * @units none
     * @values 0:Disabled, 1:Enabled
     * @warning Disabling vibration monitoring may miss structural failures
     * @see Vibration analysis and structural health monitoring
     */
    AP_Int8 fs_vibe_enabled;

    /**
     * @brief Advanced failsafe behavior options bitmask
     * @details Bitmask controlling various failsafe system behaviors and responses:
     *          Bit 0: Continue mission on RC failsafe
     *          Bit 1: Continue mission on GCS failsafe  
     *          Bit 2: Ignore pilot yaw input during RTL
     *          Additional bits control other failsafe refinements.
     * @range 0-2147483647
     * @default 0 (standard failsafe behavior)
     * @units bitmask
     * @bitmask 0:RC_Continue, 1:GCS_Continue, 2:RTL_NoOverride, 3:DualLoss_LandImmediate
     * @warning Modified failsafe behavior may reduce safety margins
     * @see Failsafe system documentation and safety analysis
     */
    AP_Int32 fs_options;

    /**
     * @brief Ground Control Station communication timeout
     * @details Time in seconds without GCS heartbeat messages before GCS failsafe
     *          is triggered. Balances between false triggering due to telemetry
     *          issues and timely response to actual communication loss.
     * @range 2.0-120.0 seconds
     * @default 5.0
     * @units seconds
     * @increment 0.1
     * @warning Short timeouts may cause false triggers; long timeouts delay emergency response
     * @see FS_GCS_ENABLE for GCS failsafe action configuration
     */
    AP_Float fs_gcs_timeout;
};

/**
 * @brief Global parameter information array for primary parameter group
 * @details External declaration of the parameter metadata array containing
 *          parameter definitions, types, storage locations, and validation
 *          information for the primary Parameters class. This array is
 *          defined in Parameters.cpp and used by the AP_Param system
 *          for parameter management.
 * 
 * @note This array must be maintained in sync with parameter declarations
 *       in both the Parameters class and the actual parameter definitions
 *       in the implementation file.
 * 
 * @see Parameters.cpp for parameter definitions and default values
 * @see AP_Param::Info structure for metadata format specification
 */
extern const AP_Param::Info        var_info[];

/**
 * @defgroup BlimpParameterCrossReferences Parameter Cross-References and Dependencies
 * @brief Critical parameter relationships affecting blimp flight behavior
 * 
 * @details Understanding parameter interdependencies is crucial for safe blimp
 *          configuration. The following relationships should be considered
 *          when tuning parameters:
 * 
 * @section velocity_limits Velocity and Control Limits
 * - MAX_VEL_XY, MAX_VEL_Z, MAX_VEL_YAW work together to define flight envelope
 * - PILOT_SPEED_DN complements MAX_VEL_Z for descent rate control
 * - THR_FILT affects response time and should be tuned with velocity limits
 * - PID_DZ affects precision and should be balanced with position limits
 * 
 * @section failsafe_chain Failsafe System Dependencies
 * - FS_GCS_ENABLE, FS_GCS_TIMEOUT, and FS_OPTIONS control GCS failsafe behavior
 * - FS_THR_ENABLE, FS_THR_VALUE, and THR_DZ control RC failsafe detection
 * - FS_EKF_ACTION and FS_EKF_THRESH control navigation failsafe response
 * - FS_VIBE_ENABLED works with vibration monitoring for structural safety
 * 
 * @section navigation_control Navigation and Position Control
 * - MAX_POS_XY, MAX_POS_Z, MAX_POS_YAW define position control precision
 * - GPS_HDOP_GOOD affects navigation quality assessment
 * - WP_NAVALT_MIN ensures safe autonomous navigation initiation
 * - RTL_ALT_TYPE, RTL_ALT, RTL_ALT_FINAL control return-to-launch behavior
 * 
 * @section flight_modes Flight Mode Configuration
 * - FLTMODE1-6 define available flight modes for mode switch positions
 * - FLTMODE_CH specifies RC channel used for mode switching
 * - INITIAL_MODE defines startup and failsafe recovery mode
 * - SIMPLE_MODE affects control interpretation in all manual modes
 * 
 * @warning Always verify parameter combinations in simulation before flight testing
 */

/**
 * @defgroup BlimpParameterMigration Parameter Migration and Compatibility
 * @brief Guidelines for parameter updates and version compatibility
 * 
 * @details Parameter migration ensures settings are preserved across firmware
 *          updates while maintaining safety and functionality.
 * 
 * @section migration_procedures Migration Procedures
 * 1. **Before Firmware Update:**
 *    - Export complete parameter list using ground control station
 *    - Document current flight performance and any custom tuning
 *    - Note any non-standard parameter values and their purpose
 * 
 * 2. **After Firmware Update:**
 *    - Allow parameter system to perform automatic migration
 *    - Verify critical safety parameters (failsafe thresholds, limits)
 *    - Revalidate flight mode configuration and auxiliary switch assignments
 *    - Perform ground testing of all systems before flight
 * 
 * @section version_compatibility Version Compatibility Matrix
 * - Format Version 1: Compatible with ArduPilot 4.3.0 and later
 * - Parameters added in new versions maintain backward compatibility
 * - Deprecated parameters are maintained for one major version cycle
 * - Critical parameter changes are announced in release notes
 * 
 * @section migration_safety Safety Considerations
 * - Always perform pre-arm checks after parameter changes
 * - Test parameter changes incrementally, not all at once
 * - Maintain known-good parameter backup for quick recovery
 * - Document parameter changes for future reference
 * 
 * @warning Parameter migration may reset some values to defaults. Always verify
 *          critical safety parameters after firmware updates.
 * 
 * @see https://ardupilot.org/blimp/docs/common-parameter-reset.html
 * @see Tools/scripts/param_conversion/ for migration utilities
 */

/**
 * @defgroup BlimpSafetyGuidelines Critical Safety Guidelines for Parameter Configuration
 * @brief Essential safety considerations for blimp parameter setup
 * 
 * @section structural_limits Structural and Envelope Safety
 * - Never exceed manufacturer's velocity limits (MAX_VEL_XY, MAX_VEL_Z)
 * - Ensure descent rates account for envelope pressure differentials
 * - Configure vibration monitoring (FS_VIBE_ENABLED) for structural health
 * - Set appropriate deadband values to prevent envelope stress from oscillation
 * 
 * @section buoyancy_considerations Buoyancy and Altitude Control
 * - Altitude control parameters must account for changing buoyancy with temperature
 * - Rapid altitude changes can cause envelope pressure issues
 * - Landing altitude parameters must account for ground effect and buoyancy
 * - Weather conditions significantly affect blimp performance and parameter effectiveness
 * 
 * @section emergency_procedures Emergency Response Configuration
 * - Always configure multiple failsafe systems (RC, GCS, GPS, battery)
 * - Test failsafe responses in safe environment before operational use
 * - Ensure INITIAL_MODE is appropriate for emergency situations
 * - Verify RTL altitude settings clear all local obstacles
 * 
 * @section operational_safety Operational Safety Requirements
 * - Regular parameter backup and verification procedures
 * - Pre-flight parameter verification checklist
 * - Environmental condition assessment for parameter adequacy
 * - Continuous monitoring of parameter effectiveness during operations
 * 
 * @warning Blimp operations have unique safety considerations compared to other
 *          aircraft types. Environmental conditions, buoyancy effects, and
 *          structural limitations require careful parameter configuration.
 */
