#pragma once

#define AP_PARAM_VEHICLE_NAME tracker

#include <AC_PID/AC_PID.h>
#include <AP_Param/AP_Param.h>

/**
 * @file Parameters.h
 * @brief AntennaTracker parameter definitions and configuration management
 * 
 * This file defines all configurable parameters for the ArduPilot AntennaTracker,
 * which provides autonomous antenna tracking of vehicles for maintaining
 * communication links and camera gimbal control.
 * 
 * @author ArduPilot Development Team
 * @version 4.6+
 * @date 2024
 */

/**
 * @brief Global parameter class for AntennaTracker configuration
 * 
 * @details The Parameters class encapsulates all configurable settings for the
 *          AntennaTracker system, including servo control parameters, PID tuning
 *          values, tracking behavior settings, and system configuration options.
 *          
 *          The AntennaTracker uses these parameters to:
 *          - Control yaw and pitch servo movements for target tracking
 *          - Configure PID controllers for smooth and accurate positioning
 *          - Set operational limits and safety boundaries
 *          - Define tracking behavior and scan patterns
 *          - Manage communication and telemetry settings
 * 
 * @warning Improper parameter configuration can result in erratic tracking behavior,
 *          servo damage, or loss of target tracking capability. Always validate
 *          parameter changes in controlled environments before field deployment.
 * 
 * @note Parameter changes are automatically saved to EEPROM and persist across
 *       power cycles. Use caution when modifying parameters during operation.
 * 
 * @see Tracker.h for the main tracker implementation
 * @see https://ardupilot.org/antennatracker/ for configuration guide
 * @see https://ardupilot.org/antennatracker/docs/parameters.html for parameter reference
 */
class Parameters {
public:

    /*
     *  The value of k_format_version determines whether the existing
     *  eeprom data is considered valid. You should only change this
     *  value under the following circumstances:
     *
     *  1) the meaning of an existing eeprom parameter changes
     *
     *  2) the value of an existing k_param_* enum value changes
     *
     *  Adding a new parameter should _not_ require a change to
     *  k_format_version except under special circumstances. If you
     *  change it anyway then all ArduPlane users will need to reload all
     *  their parameters. We want that to be an extremely rare
     *  thing. Please do not just change it "just in case".
     *
     *  To determine if a k_param_* value has changed, use the rules of
     *  C++ enums to work out the value of the neighboring enum
     *  values. If you don't know the C++ enum rules then please ask for
     *  help.
     */

    //////////////////////////////////////////////////////////////////
    // STOP!!! DO NOT CHANGE THIS VALUE UNTIL YOU FULLY UNDERSTAND THE
    // COMMENTS ABOVE. IF UNSURE, ASK ANOTHER DEVELOPER!!!
    static const uint16_t k_format_version = 1;
    //////////////////////////////////////////////////////////////////


    enum {
        // Layout version number, always key zero.
        //
        k_param_format_version = 0,
        k_param_software_type,      // deprecated

        k_param_gcs0_unused = 100,  // unused in ArduPilot-4.7
        k_param_gcs1_unused,        // unused in ArduPilot-4.7
        k_param_sysid_this_mav_old,
        k_param_sysid_my_gcs_old,
        k_param_serial0_baud,       // deprecated
        k_param_serial1_baud,       // deprecated
        k_param_imu,
        k_param_compass_enabled_deprecated,
        k_param_compass,
        k_param_ahrs,  // AHRS group
        k_param_barometer,
        k_param_scheduler,
        k_param_ins,
        k_param_sitl,
        k_param_pidPitch_old,   // deprecated
        k_param_pidYaw_old,     // deprecated
        k_param_gcs2_unused,        // unused in ArduPilot-4.7
        k_param_serial2_baud,       // deprecated

        k_param_yaw_slew_time,
        k_param_pitch_slew_time,
        k_param_min_reverse_time,

        k_param_start_latitude,
        k_param_start_longitude,
        k_param_startup_delay,
        k_param_BoardConfig,
        k_param_gps,
        k_param_scan_speed_unused, // deprecated
        k_param_proxy_mode_unused, // deprecated
        k_param_servo_pitch_type,
        k_param_onoff_yaw_rate,
        k_param_onoff_pitch_rate,
        k_param_onoff_yaw_mintime,
        k_param_onoff_pitch_mintime,
        k_param_yaw_trim,
        k_param_pitch_trim,
        k_param_yaw_range,
        k_param_pitch_range,	//deprecated
        k_param_distance_min,
        k_param_sysid_target,       // 138
        k_param_gcs3_unused,        // unused in ArduPilot-4.7
        k_param_log_bitmask,        // 140
        k_param_notify,
        k_param_can_mgr,
        k_param_battery,

        k_param_serial_manager_old = 144,     // serial manager library
        k_param_servo_yaw_type,
        k_param_alt_source,
        k_param_mavlink_update_rate,
        k_param_pitch_min,
        k_param_pitch_max,
        k_param_gcs4_unused,        // unused in ArduPilot-4.7
        k_param_gcs5_unused,        // unused in ArduPilot-4.7
        k_param_gcs6_unused,        // unused in ArduPilot-4.7

        //
        // 200 : Radio settings
        //
        k_param_channel_yaw_old = 200,
        k_param_channel_pitch_old,
        k_param_pidPitch2Srv,
        k_param_pidYaw2Srv,
        k_param_rc_channels,
        k_param_servo_channels,

        k_param_stats_old = 218,
        k_param_scripting_old = 219,

        //
        // 220: Waypoint data
        //
        k_param_command_total = 220,

        // 254,255: reserved
        k_param_gcs_pid_mask = 225,
        k_param_scan_speed_yaw,
        k_param_scan_speed_pitch,
        k_param_initial_mode,
        k_param_disarm_pwm,

        k_param_auto_opts,
        k_param_NavEKF2,
        k_param_NavEKF3,

        k_param_logger = 253, // 253 - Logging Group

        k_param_vehicle = 257, // vehicle common block of parameters
        k_param__gcs = 258,
    };

    /**
     * @brief Parameter format version for EEPROM compatibility
     * 
     * @details Internal parameter used to track parameter schema version.
     *          This value is automatically managed by the parameter system.
     *          
     * @warning Do not modify this parameter manually. Changing this value
     *          will invalidate all stored parameters and require complete
     *          reconfiguration of the tracker.
     */
    AP_Int16 format_version;

    /**
     * @brief Target vehicle system ID for tracking operations
     * 
     * @details Specifies the MAVLink system ID of the vehicle to track.
     *          The tracker will only respond to position updates from
     *          vehicles with this system ID, enabling selective tracking
     *          in multi-vehicle environments.
     * 
     * @param sysid_target MAVLink system ID of target vehicle
     * @units none
     * @range 1-255
     * @increment 1
     * @User Standard
     * @Values 1:Vehicle 1,2:Vehicle 2,255:Any Vehicle
     * 
     * @note Setting to 255 allows tracking of any vehicle that sends
     *       position updates, useful for single-vehicle operations.
     * @warning Incorrect system ID configuration will prevent target
     *          acquisition and tracking functionality.
     * 
     * @see SYSID_THISMAV for tracker's own system ID
     */
    AP_Int16 sysid_target;

    /**
     * @brief Yaw axis maximum slew rate limit
     * 
     * @details Maximum rate at which the yaw servo can move, providing
     *          smooth motion control and preventing mechanical stress.
     *          Higher values allow faster tracking but may cause
     *          oscillations or mechanical wear.
     * 
     * @param yaw_slew_time Maximum yaw movement rate
     * @units degrees/second
     * @range 0-180
     * @increment 1
     * @User Standard
     * @Values 10:Slow/Smooth,30:Normal,60:Fast,120:Very Fast
     * 
     * @note Optimal values depend on servo specifications and mechanical
     *       load. Start with conservative values and increase gradually.
     * @warning Excessive slew rates can cause servo overheating, gear
     *          wear, or loss of position accuracy.
     */
    AP_Float yaw_slew_time;

    /**
     * @brief Pitch axis maximum slew rate limit
     * 
     * @details Maximum rate at which the pitch servo can move, providing
     *          smooth elevation tracking and preventing abrupt movements
     *          that could damage equipment or lose target lock.
     * 
     * @param pitch_slew_time Maximum pitch movement rate
     * @units degrees/second
     * @range 0-90
     * @increment 1
     * @User Standard
     * @Values 5:Very Slow,15:Slow,30:Normal,60:Fast
     * 
     * @note Pitch movements typically require lower rates than yaw due
     *       to gravitational effects and mechanical constraints.
     * @warning Excessive pitch slew rates can cause tracking overshoot
     *          and potential mechanical damage to elevation mechanisms.
     */
    AP_Float pitch_slew_time;

    /**
     * @brief Minimum time for reverse direction movement
     * 
     * @details Minimum time in seconds that must elapse before the tracker
     *          can reverse direction. This prevents rapid direction changes
     *          that could cause mechanical stress or tracking instability.
     * 
     * @param min_reverse_time Minimum reverse delay
     * @units seconds
     * @range 0-10
     * @increment 0.1
     * @User Advanced
     * @Values 0:No Delay,1:Conservative,3:Standard,5:Very Conservative
     * 
     * @note Useful for mechanical systems with backlash or inertia that
     *       require settling time between direction changes.
     * @warning Setting too high may reduce tracking responsiveness for
     *          fast-moving targets or during target acquisition.
     */
    AP_Float min_reverse_time;

    /**
     * @brief Yaw scan speed in SCAN mode
     * 
     * @details Rate of yaw movement during automatic scanning operations.
     *          Used when tracker is in SCAN mode to search for targets
     *          or maintain situational awareness.
     * 
     * @param scan_speed_yaw Scanning rate for yaw axis
     * @units degrees/second
     * @range 1-180
     * @increment 1
     * @User Standard
     * @Values 5:Very Slow,10:Slow,20:Normal,45:Fast,90:Very Fast
     * 
     * @note Slower scan speeds provide better target detection but cover
     *       less area per unit time. Adjust based on operational requirements.
     * @warning Very high scan speeds may miss targets or cause mechanical
     *          stress during continuous operation.
     */
    AP_Int16 scan_speed_yaw;

    /**
     * @brief Pitch scan speed in SCAN mode
     * 
     * @details Rate of pitch movement during automatic scanning operations.
     *          Typically set lower than yaw scan speed due to smaller
     *          elevation range of interest for most tracking scenarios.
     * 
     * @param scan_speed_pitch Scanning rate for pitch axis
     * @units degrees/second
     * @range 1-90
     * @increment 1
     * @User Standard
     * @Values 2:Very Slow,5:Slow,10:Normal,20:Fast,45:Very Fast
     * 
     * @note Consider typical flight altitudes and distances when setting
     *       pitch scan speeds to ensure adequate coverage without waste.
     * @warning Excessive pitch scan rates may cause unnecessary wear on
     *          elevation mechanisms and reduce target acquisition accuracy.
     */
    AP_Int16 scan_speed_pitch;

    /**
     * @brief Tracker's home latitude position
     * 
     * @details Latitude coordinate of the tracker's fixed installation location
     *          in decimal degrees. Used for calculating bearing and distance
     *          to tracked vehicles and for initializing navigation systems.
     * 
     * @param start_latitude Home latitude coordinate
     * @units degrees
     * @range -90 to 90
     * @increment 0.0000001
     * @User Standard
     * 
     * @note Must be set accurately for proper tracking calculations. Can be
     *       obtained from GPS during initial setup or from surveyed coordinates.
     * @warning Inaccurate latitude settings will result in systematic tracking
     *          errors and incorrect distance/bearing calculations.
     * 
     * @see start_longitude for corresponding longitude coordinate
     * @see GPS_TYPE for automatic position determination
     */
    AP_Float start_latitude;

    /**
     * @brief Tracker's home longitude position
     * 
     * @details Longitude coordinate of the tracker's fixed installation location
     *          in decimal degrees. Combined with latitude for precise position
     *          reference and tracking calculations.
     * 
     * @param start_longitude Home longitude coordinate
     * @units degrees
     * @range -180 to 180
     * @increment 0.0000001
     * @User Standard
     * 
     * @note Eastern coordinates are positive, western coordinates are negative.
     *       Precision of 7 decimal places provides sub-meter accuracy.
     * @warning Incorrect longitude will cause bearing calculation errors and
     *          poor tracking performance, especially for distant targets.
     * 
     * @see start_latitude for corresponding latitude coordinate
     */
    AP_Float start_longitude;

    /**
     * @brief System startup delay before beginning operations
     * 
     * @details Time delay in seconds after power-on before the tracker begins
     *          active operations. Allows system initialization, sensor calibration,
     *          and communication establishment before tracking begins.
     * 
     * @param startup_delay Delay before active operation
     * @units seconds
     * @range 0-60
     * @increment 0.1
     * @User Standard
     * @Values 0:Immediate,5:Quick Start,10:Standard,20:Conservative,30:Extended
     * 
     * @note Useful in automated systems where other equipment needs time to
     *       initialize or when coordinating with external timing requirements.
     * @warning Insufficient startup delay may result in failed initialization
     *          or poor initial tracking performance due to uncalibrated sensors.
     */
    AP_Float startup_delay;
    /**
     * @brief Pitch servo control method selection
     * 
     * @details Selects the control algorithm used for pitch servo positioning.
     *          Different methods provide varying levels of precision, speed,
     *          and compatibility with different servo and actuator types.
     * 
     * @param servo_pitch_type Pitch servo control algorithm
     * @units none
     * @range 0-2
     * @increment 1
     * @User Standard
     * @Values 0:Position Control,1:OnOff Control,2:CR Servo Control
     * 
     * @note Position Control (0) provides smooth, precise movement for
     *       standard servos. OnOff Control (1) for simple actuators.
     *       CR Servo Control (2) for continuous rotation servos.
     * @warning Mismatched servo type and control method can cause erratic
     *          behavior, damage to servos, or complete loss of pitch control.
     * 
     * @see pidPitch2Srv for pitch control PID tuning parameters
     */
    AP_Int8  servo_pitch_type;

    /**
     * @brief Yaw servo control method selection
     * 
     * @details Selects the control algorithm used for yaw servo positioning.
     *          Must match the mechanical configuration and servo specifications
     *          for proper azimuth tracking functionality.
     * 
     * @param servo_yaw_type Yaw servo control algorithm
     * @units none
     * @range 0-2
     * @increment 1
     * @User Standard
     * @Values 0:Position Control,1:OnOff Control,2:CR Servo Control
     * 
     * @note Position Control (0) is most common for direct-drive antenna
     *       systems. CR Servo Control (2) for gear-reduced systems requiring
     *       continuous rotation capability beyond 180 degrees.
     * @warning Incorrect servo type selection can result in limited tracking
     *          range, poor accuracy, or mechanical damage from improper control.
     * 
     * @see pidYaw2Srv for yaw control PID tuning parameters
     */
    AP_Int8  servo_yaw_type;

    /**
     * @brief Altitude data source selection
     * 
     * @details Selects which altitude measurement source to use for tracking
     *          calculations. Different sources provide varying accuracy and
     *          availability depending on installation and environment.
     * 
     * @param alt_source Altitude measurement source
     * @units none
     * @range 0-2
     * @increment 1
     * @User Advanced
     * @Values 0:Barometer,1:GPS,2:GPS No Correction
     * 
     * @note Barometer (0) provides relative altitude with high precision but
     *       requires calibration. GPS (1) provides absolute altitude MSL.
     *       GPS No Correction (2) uses raw GPS altitude without filtering.
     * @warning Incorrect altitude source can cause pitch tracking errors,
     *          especially for targets at significantly different elevations.
     */
    AP_Int8  alt_source;

    /**
     * @brief MAVLink telemetry update rate
     * 
     * @details Controls the frequency of MAVLink telemetry transmissions
     *          to ground control stations. Higher rates provide more
     *          responsive monitoring but consume more bandwidth.
     * 
     * @param mavlink_update_rate Telemetry transmission frequency
     * @units Hz
     * @range 1-50  
     * @increment 1
     * @User Standard
     * @Values 1:Very Slow,4:Slow,10:Standard,20:Fast,50:Very Fast
     * 
     * @note Higher rates useful for active tracking monitoring and tuning.
     *       Lower rates sufficient for basic status monitoring and logging.
     * @warning Excessive update rates may saturate communication links and
     *          interfere with command reception in low-bandwidth scenarios.
     */
    AP_Int8  mavlink_update_rate;
    /**
     * @brief Yaw on/off control rate
     * 
     * @details Movement rate for yaw axis when using on/off servo control mode.
     *          Controls how fast the antenna moves when using simple binary
     *          control rather than proportional positioning.
     * 
     * @param onoff_yaw_rate On/off yaw movement rate
     * @units degrees/second
     * @range 1-360
     * @increment 1
     * @User Advanced
     * @Values 10:Slow,30:Normal,60:Fast,180:Very Fast
     * 
     * @note Only applicable when servo_yaw_type is set to OnOff Control (1).
     *       Rate should match mechanical capabilities and desired precision.
     * @warning Excessive rates may cause overshoot and oscillation in
     *          on/off control systems without position feedback.
     */
    AP_Float onoff_yaw_rate;

    /**
     * @brief Pitch on/off control rate
     * 
     * @details Movement rate for pitch axis when using on/off servo control mode.
     *          Determines elevation tracking speed for simple actuator systems
     *          without proportional position control.
     * 
     * @param onoff_pitch_rate On/off pitch movement rate
     * @units degrees/second
     * @range 1-90
     * @increment 1
     * @User Advanced
     * @Values 5:Slow,15:Normal,30:Fast,60:Very Fast
     * 
     * @note Only used with servo_pitch_type set to OnOff Control (1).
     *       Consider gravitational effects on elevation mechanisms.
     * @warning High rates may cause mechanical stress and poor tracking
     *          accuracy in systems without position feedback control.
     */
    AP_Float onoff_pitch_rate;

    /**
     * @brief Minimum yaw on/off activation time
     * 
     * @details Minimum time in seconds that yaw on/off control signals
     *          are maintained before changing state. Prevents rapid
     *          switching that could damage actuators or cause instability.
     * 
     * @param onoff_yaw_mintime Minimum yaw activation duration
     * @units seconds
     * @range 0.1-5
     * @increment 0.1
     * @User Advanced
     * @Values 0.1:Very Fast,0.5:Fast,1:Normal,2:Conservative,5:Very Conservative
     * 
     * @note Adjust based on actuator response time and mechanical characteristics.
     *       Longer times provide stability but reduce tracking responsiveness.
     * @warning Too short may cause actuator chatter; too long may lose targets.
     */
    AP_Float onoff_yaw_mintime;

    /**
     * @brief Minimum pitch on/off activation time
     * 
     * @details Minimum time in seconds that pitch on/off control signals
     *          are maintained. Helps stabilize elevation control in simple
     *          actuator systems without creating excessive wear.
     * 
     * @param onoff_pitch_mintime Minimum pitch activation duration
     * @units seconds
     * @range 0.1-5
     * @increment 0.1
     * @User Advanced
     * @Values 0.1:Very Fast,0.5:Fast,1:Normal,2:Conservative,5:Very Conservative
     * 
     * @note Consider mechanical inertia and settling time for elevation systems.
     *       Balance between stability and tracking responsiveness.
     * @warning Insufficient time may cause oscillation; excessive time reduces
     *          elevation tracking accuracy for moving targets.
     */
    AP_Float onoff_pitch_mintime;

    /**
     * @brief Yaw servo neutral trim adjustment
     * 
     * @details Mechanical offset correction for yaw servo neutral position.
     *          Compensates for installation misalignment, servo centering
     *          errors, or mechanical tolerances in the azimuth system.
     * 
     * @param yaw_trim Yaw servo trim offset
     * @units degrees
     * @range -45 to 45
     * @increment 0.1
     * @User Standard
     * 
     * @note Positive values rotate the antenna clockwise from the nominal
     *       neutral position. Adjust during installation for accurate pointing.
     * @warning Excessive trim values may indicate mechanical misalignment
     *          that should be corrected mechanically rather than electronically.
     * 
     * @see RC_TRIM for RC input trim adjustments
     */
    AP_Float yaw_trim;

    /**
     * @brief Pitch servo neutral trim adjustment
     * 
     * @details Mechanical offset correction for pitch servo neutral position.
     *          Compensates for installation angle errors, servo mounting
     *          tolerances, or gravitational effects on elevation mechanisms.
     * 
     * @param pitch_trim Pitch servo trim offset
     * @units degrees
     * @range -45 to 45
     * @increment 0.1
     * @User Standard
     * 
     * @note Positive values elevate the antenna above the nominal neutral
     *       position. Critical for proper horizon tracking and target acquisition.
     * @warning Large trim values may indicate installation problems that
     *          should be addressed mechanically for optimal performance.
     */
    AP_Float pitch_trim;
    /**
     * @brief Yaw axis total range of motion
     * 
     * @details Maximum angular range that the yaw servo can traverse safely.
     *          Defines the azimuth tracking limits to prevent mechanical
     *          damage and ensure proper operation within physical constraints.
     * 
     * @param yaw_range Total yaw movement range
     * @units degrees
     * @range 10-360
     * @increment 1
     * @User Standard
     * @Values 180:Half Circle,270:3/4 Circle,360:Full Circle
     * 
     * @note Set based on mechanical stops, cable management, and installation
     *       constraints. Full 360° tracking requires slip rings or rotary joints.
     * @warning Exceeding mechanical limits can cause cable damage, servo
     *          destruction, or tracking failure due to physical interference.
     * 
     * @see yaw_trim for neutral position adjustment
     */
    AP_Int16 yaw_range;

    /**
     * @brief Minimum target distance for tracking
     * 
     * @details Minimum distance in meters that targets must be from the tracker
     *          before tracking will engage. Prevents tracking of nearby objects
     *          and reduces computational load for very close targets.
     * 
     * @param distance_min Minimum tracking distance threshold
     * @units meters
     * @range 0-1000
     * @increment 1
     * @User Standard
     * @Values 0:No Limit,10:Very Close,50:Close,100:Normal,500:Far
     * 
     * @note Useful for preventing tracking of personnel near the antenna or
     *       for focusing on distant targets in multi-vehicle environments.
     * @warning Setting too high may prevent tracking of legitimate targets
     *          during takeoff, landing, or close-proximity operations.
     */
    AP_Int16 distance_min;

    /**
     * @brief Minimum pitch angle limit
     * 
     * @details Lowest elevation angle (most downward) that the pitch servo
     *          can safely reach. Prevents mechanical damage and ensures
     *          the antenna stays within operational constraints.
     * 
     * @param pitch_min Minimum pitch angle limit
     * @units degrees
     * @range -90 to 0
     * @increment 1
     * @User Standard
     * @Values -90:Straight Down,-45:45° Down,-10:Slight Down,0:Horizon
     * 
     * @note Negative values indicate downward angles below the horizontal.
     *       Consider ground clearance and mechanical stops when setting.
     * @warning Excessive downward limits may cause ground contact or
     *          interference with support structures during tracking.
     * 
     * @see pitch_max for upper elevation limit
     */
    AP_Int16 pitch_min;

    /**
     * @brief Maximum pitch angle limit
     * 
     * @details Highest elevation angle (most upward) that the pitch servo
     *          can safely reach. Defines the upper tracking boundary and
     *          prevents over-travel damage to elevation mechanisms.
     * 
     * @param pitch_max Maximum pitch angle limit
     * @units degrees
     * @range 0 to 90
     * @increment 1
     * @User Standard
     * @Values 30:Limited Up,45:45° Up,60:High Up,90:Straight Up
     * 
     * @note Positive values indicate upward angles above the horizontal.
     *       Consider zenith tracking requirements and mechanical constraints.
     * @warning Excessive upward limits may cause mechanical interference
     *          or unstable tracking behavior near zenith positions.
     */
    AP_Int16 pitch_max;
    /**
     * @brief GCS PID tuning parameter mask
     * 
     * @details Bitmask controlling which PID parameters are sent to the
     *          Ground Control Station for real-time tuning and monitoring.
     *          Enables selective transmission of PID data to reduce bandwidth.
     * 
     * @param gcs_pid_mask PID transmission selection mask
     * @units bitmask
     * @range 0-65535
     * @increment 1
     * @User Advanced
     * @Values 0:None,1:Pitch PID,2:Yaw PID,3:Both PIDs
     * 
     * @note Bit 0 enables pitch PID transmission, Bit 1 enables yaw PID.
     *       Useful for tuning and diagnostics without overwhelming telemetry.
     * @warning Enabling all PID streams may saturate low-bandwidth links
     *          and interfere with normal telemetry operation.
     */
    AP_Int16 gcs_pid_mask;

    /**
     * @brief Initial operating mode at startup
     * 
     * @details Specifies which operating mode the tracker enters after
     *          successful initialization and startup delay completion.
     *          Determines automatic behavior upon power-on.
     * 
     * @param initial_mode Startup operating mode
     * @units none
     * @range 0-6
     * @increment 1
     * @User Standard
     * @Values 0:Manual,1:Scan,2:Servo Test,3:Auto,4:Initialising,5:Stop,6:Guided
     * 
     * @note Manual mode requires RC input for control. Auto mode begins
     *       tracking when target data is received. Scan mode for target search.
     * @warning Setting inappropriate initial modes may prevent normal operation
     *          or cause unwanted movement during unattended startup.
     * 
     * @see startup_delay for initialization timing control
     */
    AP_Int8  initial_mode;

    /**
     * @brief Servo disarm PWM output value
     * 
     * @details PWM value sent to servos when the tracker is disarmed or
     *          in safe mode. Allows setting a specific position for
     *          parking or stowing the antenna safely.
     * 
     * @param disarm_pwm Disarmed servo PWM value
     * @units PWM (µs)
     * @range 800-2200
     * @increment 1
     * @User Advanced
     * @Values 1000:Low Position,1500:Neutral,2000:High Position
     * 
     * @note Value should correspond to a safe antenna position that doesn't
     *       obstruct access or create hazards when tracker is not operating.  
     * @warning Incorrect values may cause servos to drive to extreme positions
     *          when disarmed, potentially causing mechanical damage.
     */
    AP_Int8 disarm_pwm;

    /**
     * @brief Automatic mode behavior options
     * 
     * @details Bitmask controlling various automatic tracking behaviors
     *          and features when operating in AUTO mode. Enables
     *          customization of tracking response and target handling.
     * 
     * @param auto_opts Automatic mode option flags
     * @units bitmask
     * @range 0-255
     * @increment 1
     * @User Advanced
     * @Values 0:Standard,1:Scan on Lost,2:Reverse Scan,4:Continuous Track
     * 
     * @note Bit 0: Enter scan mode when target is lost
     *       Bit 1: Reverse scan direction periodically
     *       Bit 2: Maintain tracking even with poor signal quality
     * @warning Enabling all options simultaneously may cause conflicts
     *          in tracking behavior or excessive power consumption.
     */
    AP_Int8 auto_opts;

    /**
     * @brief Total number of stored waypoint commands
     * 
     * @details Number of mission commands stored in EEPROM, typically
     *          used for storing HOME position and rally points. In tracker
     *          applications, this is usually 1 for the HOME location.
     * 
     * @param command_total Number of stored mission commands
     * @units count
     * @range 0-255
     * @increment 1
     * @User Advanced
     * 
     * @note Automatically managed by mission upload system. Manual changes
     *       not typically required unless recovering from corruption.
     * @warning Incorrect values may prevent proper mission loading or
     *          cause navigation system initialization failures.
     */
    AP_Int8 command_total;

    /**
     * @brief Data logging selection bitmask
     * 
     * @details Controls which data types are logged to onboard storage.
     *          Enables selective logging to manage storage space and
     *          focus on relevant tracking performance data.
     * 
     * @param log_bitmask Logging type selection mask
     * @units bitmask
     * @range 0-2147483647
     * @increment 1
     * @User Standard
     * @Values 0:Disabled,830:Standard,65535:Everything,131071:Nearly Everything
     * 
     * @note Common bits: Attitude=2, GPS=4, Motors=128, IMU=512
     *       Standard tracking needs: GPS, Attitude, Motors for analysis
     * @warning Logging everything may quickly fill storage and reduce
     *          available log duration for extended tracking sessions.
     * 
     * @see https://ardupilot.org/copter/docs/logmessages.html for bit definitions
     */
    AP_Int32 log_bitmask;

    /**
     * @brief Pitch servo PID controller
     * 
     * @details Advanced PID controller for pitch (elevation) servo positioning.
     *          Provides precise, stable control of antenna elevation tracking
     *          with automatic tuning capabilities and anti-windup protection.
     * 
     * The PID controller implements the standard control equation:
     * Output = Kp*error + Ki*∫error*dt + Kd*d(error)/dt
     * 
     * Key sub-parameters:
     * - P: Proportional gain (primary response)
     * - I: Integral gain (steady-state error correction)  
     * - D: Derivative gain (dampening and stability)
     * - IMAX: Integral windup protection limit
     * - FLTD: Derivative filtering (noise reduction)
     * - FLTT: Target filtering (smoothing)
     * - FLTE: Error filtering (noise immunity)
     * - FF: Feedforward gain (predictive control)
     * - SMAX: Maximum slew rate (rate limiting)
     * 
     * @param pidPitch2Srv Pitch axis PID controller instance
     * 
     * @note Default values (0.2, 0.0, 0.05, 0.02, 4000.0, 0.0, 0.0, 0.0, 0.1):
     *       P=0.2: Moderate proportional response suitable for most servos
     *       I=0.0: No integral action initially (add if steady-state error exists)
     *       D=0.05: Light derivative action for stability
     *       IMAX=0.02: Conservative integral limit to prevent windup
     *       FF=0.0: No feedforward (enable for faster response if needed)
     * 
     * @warning Improper PID tuning can cause:
     *          - Oscillation and instability (too much P or D gain)
     *          - Sluggish response (insufficient P gain)
     *          - Steady-state errors (insufficient I gain)
     *          - Servo overheating (excessive control activity)
     * 
     * Tuning Guidelines:
     * 1. Start with P=0.1, I=0, D=0 and increase P until slight oscillation
     * 2. Reduce P by 20% and add small D (0.01-0.1) to improve damping
     * 3. Add I gain (0.01-0.1) only if steady-state error exists
     * 4. Use IMAX to prevent integral windup (typically 10-50% of full output)
     * 5. Enable filtering (FLTD, FLTT) if noise or vibration is present
     * 
     * @see servo_pitch_type for servo control method selection
     * @see pitch_min, pitch_max for mechanical limits
     * @see https://ardupilot.org/antennatracker/docs/tuning-the-tracker.html
     */
    AC_PID         pidPitch2Srv;

    /**
     * @brief Yaw servo PID controller
     * 
     * @details Advanced PID controller for yaw (azimuth) servo positioning.
     *          Provides precise, stable control of antenna azimuth tracking
     *          with consideration for continuous rotation and angle wrapping.
     * 
     * The PID controller uses the same control equation as pitch:
     * Output = Kp*error + Ki*∫error*dt + Kd*d(error)/dt
     * 
     * Special considerations for yaw control:
     * - Angle wrapping: Handles 0°/360° boundary correctly
     * - Continuous rotation: Supports unlimited azimuth range
     * - Wind loading: May require different gains than pitch due to weather vane effects
     * - Inertia effects: Typically needs less D gain than pitch due to horizontal motion
     * 
     * @param pidYaw2Srv Yaw axis PID controller instance
     * 
     * @note Default values identical to pitch PID for consistency:
     *       P=0.2: Moderate proportional response
     *       I=0.0: No integral action initially
     *       D=0.05: Light derivative action
     *       IMAX=0.02: Conservative integral limit
     *       
     *       Yaw axis often requires:
     *       - Lower D gain due to less gravitational effects
     *       - Higher I gain to overcome friction and wind loading
     *       - Different IMAX based on actuator torque characteristics
     * 
     * @warning Yaw-specific tuning considerations:
     *          - Excessive P gain may cause hunting around the target
     *          - Weather vane effects may require I gain for steady wind
     *          - Fast yaw movements may require rate limiting (SMAX)
     *          - Continuous rotation systems need special mechanical considerations
     * 
     * Yaw Tuning Guidelines:
     * 1. Follow same basic tuning sequence as pitch PID
     * 2. Consider reducing D gain by 50% compared to pitch
     * 3. May need higher I gain (0.05-0.2) for wind compensation
     * 4. Use SMAX to prevent rapid azimuth changes that stress mechanics
     * 5. Test tracking in various wind conditions for final validation
     * 
     * @see servo_yaw_type for servo control method selection
     * @see yaw_range for mechanical travel limits
     * @see yaw_slew_time for additional rate limiting
     */
    AC_PID         pidYaw2Srv;

    /**
     * @brief Parameters class constructor with PID initialization
     * 
     * @details Initializes the Parameters class and sets default values for
     *          both pitch and yaw PID controllers. Default values are chosen
     *          to provide stable operation on most antenna tracker configurations
     *          while remaining conservative to prevent damage during initial setup.
     * 
     * PID Constructor Parameters (in order):
     * @param initial_p     Proportional gain (0.2)
     * @param initial_i     Integral gain (0.0)
     * @param initial_d     Derivative gain (0.05)
     * @param initial_imax  Integral maximum (0.02)
     * @param initial_filt_d Derivative filter frequency (4000.0 Hz)
     * @param initial_filt_t Target filter frequency (0.0 Hz - disabled)
     * @param initial_filt_e Error filter frequency (0.0 Hz - disabled) 
     * @param initial_ff    Feedforward gain (0.0)
     * @param initial_smax  Maximum slew rate (0.1)
     * 
     * Default Value Rationale:
     * - P=0.2: Moderate gain providing reasonable response without overshoot
     * - I=0.0: Disabled initially to prevent windup during tuning
     * - D=0.05: Light damping to improve stability and reduce overshoot
     * - IMAX=0.02: Low limit to prevent excessive integral buildup
     * - FILT_D=4000: High frequency (minimal filtering) for fast response
     * - FILT_T/E=0: Disabled for maximum responsiveness during initial setup
     * - FF=0.0: No feedforward action initially (advanced tuning feature)
     * - SMAX=0.1: Conservative rate limit to prevent aggressive movements
     * 
     * @note These default values work well for:
     *       - Standard analog servos with 1-2 second travel time
     *       - Direct-drive antenna systems without gear reduction
     *       - Installation without significant wind loading or vibration
     *       - Tracking distances of 100m to several kilometers
     * 
     * @warning Default values may require adjustment for:
     *          - High-inertia or gear-reduced systems (reduce P, increase I)
     *          - Very fast servos or actuators (increase D, reduce P)
     *          - High-vibration environments (enable filtering)
     *          - Extreme weather conditions (adjust I for wind compensation)
     * 
     * @see pidPitch2Srv and pidYaw2Srv documentation for detailed tuning guidance
     * @see https://ardupilot.org/antennatracker/docs/tuning-the-tracker.html
     */
    Parameters() :
        pidPitch2Srv(0.2, 0.0f, 0.05f, 0.02f, 4000.0f, 0.0f, 0.0f, 0.0f, 0.1f),
        pidYaw2Srv  (0.2, 0.0f, 0.05f, 0.02f, 4000.0f, 0.0f, 0.0f, 0.0f, 0.1f)
        {}
}; // End of Parameters class

/**
 * @brief Parameter information table for AP_Param system
 * 
 * @details External declaration of the parameter information table that defines
 *          the mapping between parameter names, storage locations, and metadata
 *          for the ArduPilot parameter system. This table is defined in
 *          Parameters.cpp and contains the complete parameter schema.
 * 
 * The var_info table includes:
 * - Parameter names and group associations
 * - EEPROM storage locations and key mappings
 * - Default values and validation ranges
 * - Parameter type information and flags
 * - Group hierarchies for organized parameter management
 * 
 * @note This table is automatically processed by the AP_Param system to
 *       provide parameter storage, validation, and ground control station
 *       integration. Changes to parameter definitions must be reflected
 *       in both this header and the corresponding var_info table.
 * 
 * @warning Modifying the var_info table structure or key assignments can
 *          invalidate stored parameters and require complete reconfiguration.
 *          Always increment k_format_version when making incompatible changes.
 * 
 * @see Parameters.cpp for the complete var_info table implementation
 * @see AP_Param.h for parameter system documentation
 */
extern const AP_Param::Info var_info[];

/**
 * @page antenna_tracker_configuration AntennaTracker Configuration Examples
 * 
 * @section basic_setup Basic Tracker Setup
 * 
 * For a standard antenna tracker with analog servos:
 * @code
 * // Set tracker home position (required)
 * STAT_LAT = 40.123456    // Decimal degrees latitude
 * STAT_LON = -74.654321   // Decimal degrees longitude
 * 
 * // Configure servo types for standard position servos
 * SERVO_PITCH_TYPE = 0    // Position control
 * SERVO_YAW_TYPE = 0      // Position control
 * 
 * // Set mechanical limits based on installation
 * YAW_RANGE = 360         // Full rotation capability
 * PITCH_MIN = -10         // 10 degrees below horizon
 * PITCH_MAX = 90          // Straight up capability
 * 
 * // Conservative slew rates for initial testing
 * YAW_SLEW_TIME = 30      // 30 degrees/second max
 * PITCH_SLEW_TIME = 15    // 15 degrees/second max
 * @endcode
 * 
 * @section advanced_tuning Advanced PID Tuning Example
 * 
 * For a high-performance tracker requiring precise positioning:
 * @code
 * // Pitch PID tuning for precision elevation control
 * ATC_ANG_PIT_P = 0.15    // Reduced P gain for stability
 * ATC_ANG_PIT_I = 0.08    // Integral gain for steady-state accuracy
 * ATC_ANG_PIT_D = 0.03    // Derivative gain for damping
 * ATC_ANG_PIT_IMAX = 0.05 // Integral windup protection (5% of output)
 * ATC_ANG_PIT_FLTD = 20   // 20Hz derivative filtering for noise
 * 
 * // Yaw PID tuning for smooth azimuth tracking  
 * ATC_ANG_YAW_P = 0.12    // Lower P gain (less gravitational effects)
 * ATC_ANG_YAW_I = 0.15    // Higher I gain for wind compensation
 * ATC_ANG_YAW_D = 0.02    // Minimal D gain for horizontal motion
 * ATC_ANG_YAW_IMAX = 0.08 // Higher integral limit for environmental factors
 * @endcode
 * 
 * @section safety_configuration Safety and Failsafe Configuration
 * 
 * Essential safety parameters for reliable operation:
 * @code
 * // Target filtering and safety
 * SYSID_TARGET = 1        // Track only vehicle with System ID 1
 * DISTANCE_MIN = 10       // Don't track targets closer than 10 meters
 * 
 * // Operational modes and startup
 * INITIAL_MODE = 1        // Start in SCAN mode to search for targets
 * STARTUP_DELAY = 5       // 5-second delay for system initialization
 * 
 * // Servo safety
 * DISARM_PWM = 1500       // Park servos at neutral when disarmed
 * MIN_REVERSE_TIME = 1.0  // 1 second minimum between direction changes
 * @endcode
 * 
 * @section troubleshooting Common Configuration Issues
 * 
 * @subsection oscillation Servo Oscillation Problems
 * - Reduce proportional gains (ATC_ANG_PIT_P, ATC_ANG_YAW_P)
 * - Increase derivative filtering (ATC_ANG_PIT_FLTD, ATC_ANG_YAW_FLTD)
 * - Check for mechanical backlash or loose connections
 * - Verify servo control signals are clean and properly grounded
 * 
 * @subsection tracking_accuracy Poor Tracking Accuracy
 * - Verify STAT_LAT and STAT_LON are precisely set
 * - Check ALT_SOURCE setting matches installation (GPS vs Barometer)
 * - Calibrate compass and verify declination settings
 * - Adjust trim values (YAW_TRIM, PITCH_TRIM) for mechanical alignment
 * - Increase integral gains if steady-state errors persist
 * 
 * @subsection mechanical_limits Mechanical Limit Problems
 * - Set YAW_RANGE to match actual mechanical travel
 * - Configure PITCH_MIN and PITCH_MAX based on physical stops
 * - Use appropriate slew rate limits to prevent damage
 * - Consider cable management and clearance requirements
 * 
 * @section references Related Documentation
 * 
 * - ArduPilot AntennaTracker User Guide: https://ardupilot.org/antennatracker/
 * - Parameter Reference: https://ardupilot.org/antennatracker/docs/parameters.html
 * - Tuning Guide: https://ardupilot.org/antennatracker/docs/tuning-the-tracker.html
 * - Hardware Installation: https://ardupilot.org/antennatracker/docs/installation.html
 * - Mission Planner Setup: https://ardupilot.org/planner/docs/mission-planner-antenna-tracker.html
 * 
 * @see Tracker.h for the main tracker implementation class
 * @see mode.h for tracking mode implementations
 * @see AP_Param.h for parameter system documentation
 */
