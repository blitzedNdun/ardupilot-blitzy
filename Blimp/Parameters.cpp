#include "Blimp.h"

/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @file Blimp parameter definitions and configuration system
 * 
 * This file implements the parameter management system for the ArduPilot Blimp autopilot.
 * Parameters are stored persistently in EEPROM/Flash memory and provide runtime configuration
 * of all vehicle systems including flight control, navigation, sensors, and communication.
 * 
 * The parameter system is built on the AP_Param framework which provides:
 * - Persistent storage with EEPROM/Flash memory management
 * - Parameter versioning and migration for firmware upgrades
 * - Hierarchical parameter organization with groups and subgroups
 * - Type-safe parameter access with validation
 * - Ground control station integration via MAVLink
 * 
 * Parameter Organization:
 * - Primary parameters: Defined in main Parameters class (Parameters.h)
 * - Extended parameters: Defined in ParametersG2 class for >256 parameter limit
 * - Library parameters: Referenced via GOBJECT macro for shared subsystems
 * - Vehicle-specific parameters: Unique to Blimp vehicle configuration
 * 
 * Storage Layout:
 * - Parameters stored in EEPROM/Flash with unique numeric keys
 * - Parameter groups organized by functional subsystem
 * - Version control through k_format_version for compatibility
 * - Automatic migration during firmware updates
 * 
 * @note Parameter changes require careful consideration of EEPROM layout compatibility
 * @see Parameters.h for parameter enumeration and type definitions
 * @see AP_Param library documentation for framework details
 */

// Default frame class configuration for Blimp vehicle type
// This defines the primary vehicle configuration affecting motor layout and control algorithms
#define DEFAULT_FRAME_CLASS 0

/**
 * @brief Primary parameter information table for Blimp vehicle
 * 
 * This array defines all parameters available for the Blimp autopilot, providing the
 * complete configuration interface for vehicle operation. Each entry specifies:
 * 
 * Parameter Entry Structure:
 * - Storage type (GSCALAR for simple types, GOBJECT for complex objects)
 * - Variable reference (links to actual storage in Parameters class)
 * - Parameter name (string identifier used by ground control stations)
 * - Default value (initial value when parameter is first created)
 * - Metadata (@Param, @DisplayName, @Description, etc.)
 * 
 * Parameter Storage Macros:
 * - GSCALAR(): Simple scalar parameters (int, float, bool) stored directly
 * - GOBJECT(): Complex parameter objects with their own parameter tables
 * - GOBJECTPTR(): Pointer-based parameter objects for optional subsystems
 * - GOBJECTN(): Named parameter objects with specific instance references
 * 
 * Parameter Organization Groups:
 * 1. System Configuration: Format version, frame type, operational modes
 * 2. Flight Control: PID controllers, limits, deadbands, filters
 * 3. Safety Systems: Failsafes, arming checks, crash detection
 * 4. Navigation: GPS settings, position/velocity limits, flight modes
 * 5. Communication: Telemetry, logging, MAVLink configuration  
 * 6. Hardware Integration: Sensors, actuators, peripheral devices
 * 
 * Parameter Naming Convention:
 * - Top-level parameters use descriptive names (e.g., "PILOT_THR_FILT")
 * - Library parameters use prefixes (e.g., "COMPASS_", "GPS_", "BARO_")
 * - Parameter groups organized by functional subsystem
 * - Consistent units and ranges specified in metadata
 * 
 * EEPROM Storage:
 * - Each parameter assigned unique key from Parameters enum (Parameters.h)
 * - Storage managed by AP_Param framework with automatic serialization
 * - Parameter changes written immediately to non-volatile memory
 * - Checksums and validation ensure data integrity across power cycles
 * 
 * @note Parameter order in this array affects EEPROM layout - changes require version increment
 * @note Default values should match vehicle-specific safe operational parameters
 * @see AP_Param::Info structure for detailed field descriptions
 * @see Parameters.h enum for parameter key assignments
 */
const AP_Param::Info Blimp::var_info[] = {
    /**
     * SYSTEM CONFIGURATION PARAMETERS
     * These parameters control fundamental vehicle configuration and versioning.
     * Changes to these parameters may require system restart or recalibration.
     */
    
    // @Param: FORMAT_VERSION
    // @DisplayName: Eeprom format version number
    // @Description: This value is incremented when changes are made to the eeprom format
    // @User: Advanced
    // Parameter versioning system - critical for firmware compatibility and parameter migration
    // When parameter layout changes, this version is incremented to trigger automatic conversion
    // of existing parameters to new format. Version 0 indicates initial/default parameter set.
    GSCALAR(format_version, "FORMAT_VERSION",   0),

    // Legacy parameter slots - These parameters have been moved to new locations
    // SYSID_THISMAV was here - now in MAV_SYSID (see parameter conversion in load_parameters())
    // SYSID_MYGCS was here - now in MAV_GCS_SYSID (see parameter conversion in load_parameters())

    /**
     * PILOT CONTROL INTERFACE PARAMETERS
     * These parameters configure how pilot inputs are processed and filtered.
     * They directly affect vehicle responsiveness and control feel.
     */

    // @Param: PILOT_THR_FILT
    // @DisplayName: Throttle filter cutoff
    // @Description: Throttle filter cutoff (Hz) - active whenever altitude control is inactive - 0 to disable
    // @User: Advanced
    // @Units: Hz
    // @Range: 0 10
    // @Increment: 0.5
    // Low-pass filter for throttle input to smooth pilot commands and reduce control jitter
    // Applied only during manual throttle control, bypassed in autonomous modes
    // Higher values (5-10Hz) provide more responsive control, lower values (1-3Hz) provide smoother flight
    GSCALAR(throttle_filt,  "PILOT_THR_FILT",     0),

    // @Param: PILOT_THR_BHV
    // @DisplayName: Throttle stick behavior
    // @Description: Bitmask containing various throttle stick options. TX with sprung throttle can set PILOT_THR_BHV to "1" so motor feedback when landed starts from mid-stick instead of bottom of stick.
    // @User: Standard
    // @Bitmask: 0:Feedback from mid stick,1:High throttle cancels landing,2:Disarm on land detection
    // Configures throttle stick interpretation for different transmitter types and flight operations
    // Bit 0: Changes thrust reference point from bottom-stick to mid-stick (useful for spring-loaded throttles)
    // Bit 1: Allows high throttle input to cancel automatic landing sequences
    // Bit 2: Enables automatic disarming when landing is detected (safety feature)
    GSCALAR(throttle_behavior, "PILOT_THR_BHV", 0),

    // Legacy parameter location - SerialManager was here, now managed through toplevel conversion

    /**
     * GROUND CONTROL STATION (GCS) COMMUNICATION PARAMETERS
     * These parameters manage telemetry and communication with ground control stations.
     */

    // @Param: GCS_PID_MASK
    // @DisplayName: GCS PID tuning mask
    // @Description: bitmask of PIDs to send MAVLink PID_TUNING messages for
    // @User: Advanced
    // @Bitmask: 0:VELX,1:VELY,2:VELZ,3:VELYAW,4:POSX,5:POSY,6:POZ,7:POSYAW
    // Controls which PID controller data is streamed to ground control station for real-time tuning
    // Each bit enables telemetry for specific control axes (velocity and position controllers)
    // Used by ground stations to display PID performance graphs and enable live parameter tuning
    // Set to 0 to disable PID telemetry and reduce telemetry bandwidth usage
    GSCALAR(gcs_pid_mask, "GCS_PID_MASK",     0),

    /**
     * FAILSAFE SYSTEM PARAMETERS
     * These parameters configure automated safety responses when critical systems fail.
     * Failsafes provide multiple layers of protection to ensure safe vehicle recovery.
     */

    // @Param: FS_GCS_ENABLE
    // @DisplayName: Ground Station Failsafe Enable
    // @Description: Controls whether failsafe will be invoked (and what action to take) when connection with Ground station is lost for at least 5 seconds. See FS_OPTIONS param for additional actions, or for cases allowing Mission continuation, when GCS failsafe is enabled.
    // @Values: 0:Disabled/NoAction,5:Land
    // @User: Standard
    // Ground Control Station communication loss failsafe - triggers when MAVLink heartbeat missing
    // Timeout period controlled by FS_GCS_TIMEOUT parameter (default 5 seconds)
    // Action depends on flight mode: may continue mission, return to launch, or land immediately
    // Critical safety feature preventing flyaways when communication is lost
    GSCALAR(failsafe_gcs, "FS_GCS_ENABLE", FS_GCS_DISABLED),

    /**
     * GPS NAVIGATION SYSTEM PARAMETERS
     * These parameters control GPS-based navigation and position accuracy requirements.
     */

    // @Param: GPS_HDOP_GOOD
    // @DisplayName: GPS Hdop Good
    // @Description: GPS Hdop value at or below this value represent a good position.  Used for pre-arm checks
    // @Range: 100 900
    // @User: Advanced
    // Horizontal Dilution of Precision (HDOP) threshold for GPS position quality
    // HDOP represents GPS accuracy: lower values indicate better precision
    // Used during pre-arm checks to ensure sufficient GPS accuracy before flight
    // Typical values: 200 (good), 300 (acceptable), 500+ (poor accuracy)
    // Prevents arming with degraded GPS signal that could cause navigation errors
    GSCALAR(gps_hdop_good, "GPS_HDOP_GOOD", GPS_HDOP_GOOD_DEFAULT),

    /**
     * THROTTLE FAILSAFE SYSTEM
     * Provides safety response when radio control throttle signal is lost or becomes invalid.
     */

    // @Param: FS_THR_ENABLE
    // @DisplayName: Throttle Failsafe Enable
    // @Description: The throttle failsafe allows you to configure a software failsafe activated by a setting on the throttle input channel
    // @Values:  0:Disabled,3:Enabled always Land
    // @User: Standard
    // Radio control throttle failsafe configuration - monitors throttle channel PWM signal
    // Triggers when throttle PWM drops below FS_THR_VALUE threshold (typically indicates radio loss)
    // Always configured to execute LAND mode for blimps due to low energy density
    // Critical safety feature preventing loss of control when radio communication fails
    GSCALAR(failsafe_throttle,  "FS_THR_ENABLE",   FS_THR_ENABLED_ALWAYS_RTL),

    // @Param: FS_THR_VALUE
    // @DisplayName: Throttle Failsafe Value
    // @Description: The PWM level in microseconds on channel 3 below which throttle failsafe triggers
    // @Range: 910 1100
    // @Units: PWM
    // @Increment: 1
    // @User: Standard
    // PWM threshold value for throttle failsafe detection (microseconds)
    // Standard RC systems output 1000-2000μs, failsafe typically triggers around 950μs
    // Value must be set below normal throttle range but above receiver failsafe output
    // Requires proper RC transmitter and receiver failsafe configuration for reliability
    GSCALAR(failsafe_throttle_value, "FS_THR_VALUE",      FS_THR_VALUE_DEFAULT),

    // @Param: THR_DZ
    // @DisplayName: Throttle deadzone
    // @Description: The deadzone above and below mid throttle in PWM microseconds. Used in AltHold, Loiter, PosHold flight modes
    // @User: Standard
    // @Range: 0 300
    // @Units: PWM
    // @Increment: 1
    // Throttle stick deadzone around center position to prevent unwanted altitude changes
    // Creates null zone around mid-stick where small stick movements are ignored
    // Reduces altitude drift from transmitter centering imperfections and pilot hand tremor
    // Larger values provide more stable hover but reduce throttle sensitivity
    GSCALAR(throttle_deadzone,  "THR_DZ",    THR_DZ_DEFAULT),

    /**
     * FLIGHT MODE CONFIGURATION SYSTEM
     * 
     * Flight modes define vehicle behavior and control response characteristics.
     * The Blimp supports multiple flight modes accessed via RC channel switch positions:
     * 
     * Available Flight Modes:
     * - LAND: Automatic descent and landing sequence
     * - MANUAL: Direct pilot control of all axes (no stabilization)
     * - VELOCITY: Pilot inputs control velocity rather than attitude
     * - LOITER: GPS position hold with pilot override capability
     * 
     * Mode Selection:
     * - Flight mode channel (typically channel 5) divided into 6 PWM ranges
     * - Each range (200μs wide) corresponds to one flight mode
     * - Smooth transitions between modes when channel value changes
     * - Safety interlocks prevent dangerous mode transitions
     * 
     * PWM Range Mapping:
     * - FLTMODE1: ≤1230μs  (typically switch position 1)
     * - FLTMODE2: 1231-1360μs (switch position 2)
     * - FLTMODE3: 1361-1490μs (switch position 3)
     * - FLTMODE4: 1491-1620μs (switch position 4)
     * - FLTMODE5: 1621-1749μs (switch position 5)
     * - FLTMODE6: ≥1750μs (switch position 6)
     */

    // @Param: FLTMODE1
    // @DisplayName: Flight Mode 1
    // @Description: Flight mode when Channel 5 pwm is <= 1230
    // @Values: 0:LAND,1:MANUAL,2:VELOCITY,3:LOITER
    // @User: Standard
    // Flight mode for lowest switch position - typically assigned to safest mode
    // LAND mode recommended for emergency situations requiring immediate descent
    // Mode changes require sufficient GPS accuracy and sensor health for autonomous modes
    GSCALAR(flight_mode1, "FLTMODE1",               (uint8_t)FLIGHT_MODE_1),

    // @Param: FLTMODE2
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 2
    // @Description: Flight mode when Channel 5 pwm is >1230, <= 1360
    // Second flight mode position - often configured for manual control or velocity mode
    GSCALAR(flight_mode2, "FLTMODE2",               (uint8_t)FLIGHT_MODE_2),

    // @Param: FLTMODE3
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 3
    // @Description: Flight mode when Channel 5 pwm is >1360, <= 1490
    // Third flight mode position - typically assigned to stabilized or assisted flight mode
    GSCALAR(flight_mode3, "FLTMODE3",               (uint8_t)FLIGHT_MODE_3),

    // @Param: FLTMODE4
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 4
    // @Description: Flight mode when Channel 5 pwm is >1490, <= 1620
    // Fourth flight mode position - commonly used for GPS-assisted modes
    GSCALAR(flight_mode4, "FLTMODE4",               (uint8_t)FLIGHT_MODE_4),

    // @Param: FLTMODE5
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 5
    // @Description: Flight mode when Channel 5 pwm is >1620, <= 1749
    // Fifth flight mode position - advanced autonomous modes typically assigned here
    GSCALAR(flight_mode5, "FLTMODE5",               (uint8_t)FLIGHT_MODE_5),

    // @Param: FLTMODE6
    // @CopyFieldsFrom: FLTMODE1
    // @DisplayName: Flight Mode 6
    // @Description: Flight mode when Channel 5 pwm is >=1750
    // Sixth flight mode position - highest switch setting, often reserved for advanced modes
    GSCALAR(flight_mode6, "FLTMODE6",               (uint8_t)FLIGHT_MODE_6),

    // @Param: FLTMODE_CH
    // @DisplayName: Flightmode channel
    // @Description: RC Channel to use for flight mode control
    // @Values: 0:Disabled,5:Channel5,6:Channel6,7:Channel7,8:Channel8
    // @User: Advanced
    // RC channel assignment for flight mode selection (typically a 3 or 6-position switch)
    // Channel 5 is standard, but can be reassigned to other channels as needed
    // Set to 0 to disable RC flight mode switching (uses INITIAL_MODE only)
    // Must correspond to actual switch channel on transmitter for proper operation
    GSCALAR(flight_mode_chan, "FLTMODE_CH",         CH_MODE_DEFAULT),

    // @Param: INITIAL_MODE
    // @DisplayName: Initial flight mode
    // @Description: This selects the mode to start in on boot.
    // @CopyValuesFrom: FLTMODE1
    // @User: Advanced
    // Default flight mode activated at system startup before RC input is available
    // Should be set to safest mode (typically MANUAL) to prevent unexpected autonomous behavior
    // Mode will change based on flight mode channel position once RC signal is acquired
    // Used as fallback when flight mode channel is disabled or invalid
    GSCALAR(initial_mode,        "INITIAL_MODE",     (uint8_t)Mode::Number::MANUAL),

    /**
     * DATA LOGGING SYSTEM CONFIGURATION
     * Controls onboard flight data recording for analysis and debugging.
     */

    // @Param: LOG_BITMASK
    // @DisplayName: Log bitmask
    // @Description: Bitmap of what log types to enable in on-board logger. This value is made up of the sum of each of the log types you want to be saved. On boards supporting microSD cards or other large block-storage devices it is usually best just to enable all basic log types by setting this to 65535.
    // @Bitmask: 0:Fast Attitude,1:Medium Attitude,2:GPS,3:System Performance,4:Control Tuning,6:RC Input,7:IMU,9:Battery Monitor,10:RC Output,12:PID,13:Compass
    // @User: Standard
    // Configures which data streams are recorded to onboard storage (SD card or dataflash)
    // Each bit enables a specific log message type for post-flight analysis
    // Higher rates (Fast Attitude, IMU) consume more storage but provide detailed flight data
    // Essential for performance tuning, fault diagnosis, and flight behavior analysis
    // Set to 65535 to enable all logging on boards with sufficient storage capacity
    GSCALAR(log_bitmask,    "LOG_BITMASK",          DEFAULT_LOG_BITMASK),

    /**
     * VEHICLE ARMING AND SAFETY SYSTEM
     * 
     * The arming system provides comprehensive pre-flight safety checks before allowing
     * motor operation. This is a complex parameter object (GOBJECT) that contains
     * multiple sub-parameters for different safety aspects.
     * 
     * Arming System Functions:
     * - Hardware validation (sensors, actuators, power systems)
     * - Software validation (parameters, calibration, GPS lock)
     * - Safety interlocks (switch positions, flight mode validation)
     * - Pre-arm check sequences (comprehensive system health assessment)
     * 
     * Integration with AP_Param:
     * - Uses GOBJECT macro to include entire AP_Arming parameter tree
     * - Parameters accessible with "ARMING_" prefix (e.g., "ARMING_CHECK")
     * - Inherits all parameter metadata from AP_Arming library
     * - Supports vehicle-specific arming checks through AP_Arming_Blimp class
     */

    // @Group: ARMING_
    // @Path: ../libraries/AP_Arming/AP_Arming.cpp
    // Comprehensive vehicle arming and safety check system
    // Contains multiple sub-parameters controlling pre-flight validation
    // Prevents motor activation until all safety conditions are satisfied
    // Vehicle-specific implementation handles blimp-unique safety requirements
    GOBJECT(arming,                 "ARMING_", AP_Arming_Blimp),

    // @Param: DISARM_DELAY
    // @DisplayName: Disarm delay
    // @Description: Delay before automatic disarm in seconds. A value of zero disables auto disarm.
    // @Units: s
    // @Range: 0 127
    // @User: Advanced
    // Automatic disarming timeout when vehicle is landed and throttle is low
    // Prevents battery drain from motors spinning unnecessarily after landing
    // Set to 0 to disable automatic disarming (requires manual disarm)
    // Longer delays provide more time for takeoff preparation, shorter delays save battery
    GSCALAR(disarm_delay, "DISARM_DELAY",           AUTO_DISARMING_DELAY),

    /**
     * ADVANCED FAILSAFE SYSTEMS
     * These parameters control sophisticated safety systems that monitor flight-critical algorithms.
     */

    // @Param: FS_EKF_ACTION
    // @DisplayName: EKF Failsafe Action
    // @Description: Controls the action that will be taken when an EKF failsafe is invoked
    // @Values: 1:Land, 3:Land even in MANUAL
    // @User: Advanced
    // Extended Kalman Filter failsafe response when navigation estimation becomes unreliable
    // EKF monitors sensor consistency and position/velocity estimate accuracy
    // Triggers when estimate variance exceeds FS_EKF_THRESH threshold
    // Critical for preventing navigation-dependent flight modes with poor sensor data
    GSCALAR(fs_ekf_action, "FS_EKF_ACTION",    FS_EKF_ACTION_DEFAULT),

    // @Param: FS_EKF_THRESH
    // @DisplayName: EKF failsafe variance threshold
    // @Description: Allows setting the maximum acceptable compass and velocity variance
    // @Values: 0.6:Strict, 0.8:Default, 1.0:Relaxed
    // @User: Advanced
    // Statistical threshold for EKF estimation quality before triggering failsafe
    // Lower values (0.6) provide earlier warning but may trigger false alarms
    // Higher values (1.0) are more tolerant but may allow degraded navigation
    // Balance between safety and operational flexibility based on environment and sensors
    GSCALAR(fs_ekf_thresh, "FS_EKF_THRESH",    FS_EKF_THRESHOLD_DEFAULT),

    // @Param: FS_CRASH_CHECK
    // @DisplayName: Crash check enable
    // @Description: This enables automatic crash checking. When enabled the motors will disarm if a crash is detected.
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    // Automatic crash detection system monitoring for sudden impact or vehicle upset
    // Uses accelerometer data to detect abnormal deceleration patterns
    // Automatically disarms motors to prevent damage and reduce fire risk after crash
    // May occasionally trigger on hard landings - tune sensitivity if false positives occur
    GSCALAR(fs_crash_check, "FS_CRASH_CHECK",    1),

    /**
     * BLIMP-SPECIFIC FLIGHT ENVELOPE PARAMETERS
     * 
     * These parameters define the operational limits for blimp flight characteristics.
     * Unlike other ArduPilot vehicles, blimps have unique aerodynamic properties that
     * require specialized velocity and position control limits.
     * 
     * Blimp Flight Characteristics:
     * - Low thrust-to-weight ratio requiring gentle acceleration
     * - High inertia and momentum requiring predictive control
     * - Atmospheric effects (wind) have significant impact on control
     * - Safety margins must account for slower emergency responses
     * 
     * Parameter Categories:
     * - Velocity limits: Maximum rates in each axis (used by velocity controllers)
     * - Position limits: Maximum position change rates (used by position controllers)
     * - Values optimized for blimp aerodynamics and safety margins
     */

    // @Param: MAX_VEL_XY
    // @DisplayName: Max XY Velocity
    // @Description: Sets the maximum XY velocity, in m/s
    // @Range: 0.2 5
    // @User: Standard
    // Maximum horizontal velocity limit for blimp flight (forward/right axes)
    // Low default (0.5 m/s) reflects blimp's limited thrust and need for gentle maneuvering
    // Higher values increase responsiveness but may cause control instability
    // Must consider wind conditions and available control authority
    GSCALAR(max_vel_xy, "MAX_VEL_XY", 0.5),

    // @Param: MAX_VEL_Z
    // @DisplayName: Max Z Velocity
    // @Description: Sets the maximum Z velocity, in m/s
    // @Range: 0.2 5
    // @User: Standard
    // Maximum vertical velocity limit (climb/descent rate)
    // Conservative default (0.4 m/s) prevents altitude overshoots and maintains control
    // Vertical control often most critical for blimp due to buoyancy effects
    // Lower values provide smoother altitude changes, higher values improve responsiveness
    GSCALAR(max_vel_z, "MAX_VEL_Z", 0.4),

    // @Param: MAX_VEL_YAW
    // @DisplayName: Max yaw Velocity
    // @Description: Sets the maximum yaw velocity, in rad/s
    // @Range: 0.2 5
    // @User: Standard
    // Maximum rotational velocity around vertical axis (turning rate)
    // Moderate default (0.5 rad/s ≈ 28°/s) balances responsiveness with stability
    // Blimp's large moment of inertia requires careful yaw rate limiting
    // Excessive rates can cause coupling with translation due to aerodynamic effects
    GSCALAR(max_vel_yaw, "MAX_VEL_YAW", 0.5),

    // @Param: MAX_POS_XY
    // @DisplayName: Max XY Position change
    // @Description: Sets the maximum XY position change, in m/s
    // @Range: 0.1 5
    // @User: Standard
    // Maximum rate of horizontal position change for position controllers
    // Very conservative default (0.2 m/s) ensures smooth position tracking
    // Controls how aggressively position controller responds to position errors
    // Lower values provide smoother flight, higher values improve position accuracy
    GSCALAR(max_pos_xy, "MAX_POS_XY", 0.2),

    // @Param: MAX_POS_Z
    // @DisplayName: Max Z Position change
    // @Description: Sets the maximum Z position change, in m/s
    // @Range: 0.1 5
    // @User: Standard
    // Maximum rate of vertical position change for altitude control
    // Conservative default (0.15 m/s) prevents rapid altitude changes
    // Critical for maintaining stable hover and gentle altitude transitions
    // Must account for buoyancy changes and atmospheric pressure variations
    GSCALAR(max_pos_z, "MAX_POS_Z", 0.15),

    // @Param: MAX_POS_YAW
    // @DisplayName: Max Yaw Position change
    // @Description: Sets the maximum Yaw position change, in rad/s
    // @Range: 0.1 5
    // @User: Standard
    // Maximum rate of heading change for yaw position controller
    // Moderate default (0.3 rad/s ≈ 17°/s) provides smooth heading changes
    // Controls how quickly vehicle rotates to achieve target heading
    // Balance between pointing accuracy and smooth flight characteristics
    GSCALAR(max_pos_yaw, "MAX_POS_YAW", 0.3),

    // @Param: SIMPLE_MODE
    // @DisplayName: Simple mode
    // @Description: Simple mode for Position control - "forward" moves blimp in +ve X direction world-frame
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard
    // Simplified control mode that transforms pilot inputs to world-frame coordinates
    // When enabled, "forward" stick always moves blimp north regardless of heading
    // Useful for new pilots or when consistent directional control is needed
    // Disabled by default to maintain traditional body-frame control behavior
    GSCALAR(simple_mode, "SIMPLE_MODE", 0),

    // @Param: DIS_MASK
    // @DisplayName: Disable output mask
    // @Description: Mask for disabling (setting to zero) one or more of the 4 output axis in mode Velocity or Loiter
    // @Bitmask: 0:Right,1:Front,2:Down,3:Yaw
    // @User: Standard
    // Selective axis disabling for testing or specialized flight configurations
    // Each bit disables control output for specific movement axis
    // Useful for debugging control issues or testing single-axis behavior
    // Normally set to 0 for full 4-axis control in all flight modes
    GSCALAR(dis_mask, "DIS_MASK", 0),

    // @Param: PID_DZ
    // @DisplayName: Deadzone for the position PIDs
    // @Description: Output 0 thrust signal when blimp is within this distance (in meters) of the target position. Warning: If this param is greater than MAX_POS_XY param then the blimp won't move at all in the XY plane in Loiter mode as it does not allow more than a second's lag. Same for the other axes.
    // @Units: m
    // @Range: 0.1 1
    // @User: Standard
    // Position controller deadzone to prevent oscillation around target position
    // Creates null zone where small position errors don't generate control output
    // Prevents continuous motor activity when blimp is close to target position
    // Must be smaller than MAX_POS_XY to ensure controller remains functional
    GSCALAR(pid_dz, "PID_DZ", 0),

    // @Param: RC_SPEED
    // @DisplayName: ESC Update Speed
    // @Description: This is the speed in Hertz that your ESCs will receive updates
    // @Units: Hz
    // @Range: 50 490
    // @Increment: 1
    // @User: Advanced
    // PWM output update frequency for electronic speed controllers (ESCs)
    // Higher rates (400Hz) provide smoother motor control but require compatible ESCs
    // Lower rates (50Hz) compatible with standard servo PWM but less responsive
    // Must match ESC specifications to avoid motor control issues
    GSCALAR(rc_speed, "RC_SPEED",              RC_FAST_SPEED),

    /**
     * LIBRARY PARAMETER OBJECTS SECTION
     * 
     * The following parameters are complex objects (GOBJECT) from ArduPilot libraries.
     * Each object contains multiple sub-parameters organized in a hierarchical structure.
     * 
     * GOBJECT Parameter Integration:
     * - Links external library parameter tables into main parameter system
     * - Provides parameter namespace prefixes (e.g., "COMPASS_", "GPS_", "INS")
     * - Inherits all parameter metadata from library implementations
     * - Enables modular parameter management across vehicle types
     * 
     * Parameter Access:
     * - Runtime access via AP_Param::find() using full parameter name
     * - Ground control station access via MAVLink parameter protocol
     * - Library access via direct object references (e.g., compass.get_field())
     * - Parameter storage managed transparently by AP_Param framework
     * 
     * Library Parameter Responsibilities:
     * - Hardware sensor configuration (compass, GPS, IMU, barometer)
     * - Algorithm configuration (AHRS, EKF, battery monitoring)
     * - Communication setup (MAVLink, CAN, serial management)
     * - Vehicle subsystems (arming, scheduler, board configuration)
     * 
     * Integration Benefits:
     * - Consistent parameter interface across all ArduPilot vehicles
     * - Automatic parameter migration during library updates
     * - Shared parameter validation and range checking
     * - Reduced code duplication through library reuse
     */

    // Standard library parameter objects providing vehicle-independent functionality

    // @Group: COMPASS_
    // @Path: ../libraries/AP_Compass/AP_Compass.cpp
    // Magnetometer/compass sensor configuration and calibration parameters
    // Includes multiple compass support, calibration offsets, declination settings
    // Critical for accurate heading estimation and navigation
    GOBJECT(compass,        "COMPASS_", Compass),

    // @Group: INS
    // @Path: ../libraries/AP_InertialSensor/AP_InertialSensor.cpp
    // Inertial Measurement Unit (IMU) configuration for accelerometers and gyroscopes
    // Handles sensor calibration, sample rates, filtering, and multi-IMU fusion
    // Fundamental for attitude estimation and control system operation
    GOBJECT(ins,            "INS", AP_InertialSensor),

    // Legacy telemetry stream configuration (SR0 through SR6) was located here
    // These parameters have been superseded by modern streaming configuration

    // @Group: AHRS_
    // @Path: ../libraries/AP_AHRS/AP_AHRS.cpp
    // Attitude and Heading Reference System - sensor fusion for orientation estimation
    // Combines IMU, compass, and GPS data for accurate attitude and heading
    // Provides foundation for all flight control and navigation algorithms
    GOBJECT(ahrs,                   "AHRS_",    AP_AHRS),

    // @Group: BATT
    // @Path: ../libraries/AP_BattMonitor/AP_BattMonitor.cpp
    // Battery monitoring system for voltage, current, and capacity tracking
    // Supports multiple battery types and provides failsafe integration
    // Essential for flight time estimation and low battery warnings
    GOBJECT(battery,                "BATT",         AP_BattMonitor),

    // @Group: BRD_
    // @Path: ../libraries/AP_BoardConfig/AP_BoardConfig.cpp
    // Flight controller board-specific configuration and hardware setup
    // Handles board variants, safety switch, buzzer, and peripheral configuration
    // Adapts ArduPilot to different hardware platforms and capabilities
    GOBJECT(BoardConfig,            "BRD_",       AP_BoardConfig),

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    // @Group: CAN_
    // @Path: ../libraries/AP_CANManager/AP_CANManager.cpp
    // Controller Area Network (CAN) bus management for smart peripherals
    // Enables communication with CAN-based ESCs, sensors, and actuators
    // Conditional compilation based on hardware CAN support availability
    GOBJECT(can_mgr,        "CAN_",       AP_CANManager),
#endif

#if AP_SIM_ENABLED
    // Software-in-the-Loop (SITL) simulation parameters for development and testing
    // Provides realistic sensor simulation and physics modeling
    // Only included in SITL builds for simulation environment
    GOBJECT(sitl, "SIM_", SITL::SIM),
#endif

    // @Group: BARO
    // @Path: ../libraries/AP_Baro/AP_Baro.cpp
    // Barometric pressure sensor configuration for altitude measurement
    // Provides primary altitude reference and supports multiple sensors
    // Critical for altitude control and atmospheric pressure compensation
    GOBJECT(barometer, "BARO", AP_Baro),

    // @Group: GPS
    // @Path: ../libraries/AP_GPS/AP_GPS.cpp
    // Global Positioning System receiver configuration and protocol support
    // Handles multiple GPS types, RTK precision, and satellite constellation selection
    // Primary navigation reference for position control and return-to-launch functions
    GOBJECT(gps, "GPS", AP_GPS),

    // @Group: SCHED_
    // @Path: ../libraries/AP_Scheduler/AP_Scheduler.cpp
    GOBJECT(scheduler, "SCHED_", AP_Scheduler),

    // @Group: RCMAP_
    // @Path: ../libraries/AP_RCMapper/AP_RCMapper.cpp
    GOBJECT(rcmap, "RCMAP_",        RCMapper),

#if HAL_NAVEKF2_AVAILABLE
    // @Group: EK2_
    // @Path: ../libraries/AP_NavEKF2/AP_NavEKF2.cpp
    GOBJECTN(ahrs.EKF2, NavEKF2, "EK2_", NavEKF2),
#endif

#if HAL_NAVEKF3_AVAILABLE
    // @Group: EK3_
    // @Path: ../libraries/AP_NavEKF3/AP_NavEKF3.cpp
    GOBJECTN(ahrs.EKF3, NavEKF3, "EK3_", NavEKF3),
#endif

#if AP_RSSI_ENABLED
    // @Group: RSSI_
    // @Path: ../libraries/AP_RSSI/AP_RSSI.cpp
    GOBJECT(rssi, "RSSI_",  AP_RSSI),
#endif

    // @Group: NTF_
    // @Path: ../libraries/AP_Notify/AP_Notify.cpp
    GOBJECT(notify, "NTF_",  AP_Notify),

    // @Group:
    // @Path: Parameters.cpp
    // Second-generation parameters (ParametersG2) for extended parameter capacity
    // Contains parameters added after initial parameter space was filled
    // No prefix used - parameters accessed directly by name
    GOBJECT(g2, "",  ParametersG2),

    // @Group: FINS_
    // @Path: Fins.cpp
    // Blimp fin/actuator motor control system for thrust vectoring
    // Manages multiple fins for 4-axis control (roll, pitch, yaw, thrust)
    // Pointer-based object for optional hardware configurations
    GOBJECTPTR(motors, "FINS_", Fins),

    /**
     * BLIMP FLIGHT CONTROL SYSTEM - PID CONTROLLER PARAMETERS
     * 
     * This section defines the core flight control parameters for the Blimp autopilot.
     * The control system uses a cascaded architecture with two control loops:
     * 
     * 1. OUTER LOOP - Position Controllers (POSXY_, POSZ_, POSYAW_)
     *    - Input: Target position vs actual position (error in meters/radians)
     *    - Output: Target velocity commands
     *    - Function: Translates position errors into desired velocity commands
     * 
     * 2. INNER LOOP - Velocity Controllers (VELXY_, VELZ_, VELYAW_)
     *    - Input: Target velocity vs actual velocity (error in m/s or rad/s)  
     *    - Output: Actuator commands (thrust and fin deflections)
     *    - Function: Translates velocity errors into motor/fin control outputs
     * 
     * Control Flow Architecture:
     * Position Reference → Position PID → Velocity Reference → Velocity PID → Actuator Output
     * 
     * Blimp-Specific Control Challenges:
     * - Low thrust-to-weight ratio requires careful tuning to prevent oscillation
     * - High inertia means slow response to control inputs
     * - Atmospheric disturbances (wind) require robust integral action
     * - Coupling between axes due to fin configurations and aerodynamics
     * 
     * PID Parameter Functions:
     * - P (Proportional): Immediate response to current error
     * - I (Integral): Corrects steady-state errors and wind compensation  
     * - D (Derivative): Reduces overshoot and improves stability
     * - FF (Feed Forward): Improves tracking of changing references
     * - IMAX: Limits integral windup during large errors
     * - FLT: Input filtering to reduce noise and improve stability
     * 
     * Tuning Guidelines:
     * - Start with velocity controllers (inner loop) before position controllers
     * - Use conservative P gains due to blimp's low control authority
     * - Increase I gains gradually for wind disturbance rejection
     * - D gains often small or zero due to low-frequency blimp dynamics
     * - Filter settings critical due to atmospheric turbulence effects
     * 
     * @note All PID objects use AP_Param framework for persistent storage
     * @note Parameters automatically appear in ground control station interfaces
     * @see AC_PID class documentation for detailed parameter descriptions
     */

    // VELOCITY CONTROL SYSTEM - Inner control loop converting velocity errors to actuator commands

    // @Param: VELXY_P
    // @DisplayName: Velocity (horizontal) P gain
    // @Description: Velocity (horizontal) P gain.  Converts the difference between desired and actual velocity to a target acceleration
    // @Range: 0.1 6.0
    // @Increment: 0.1
    // @User: Advanced
    
    // @Param: VELXY_I
    // @DisplayName: Velocity (horizontal) I gain
    // @Description: Velocity (horizontal) I gain.  Corrects long-term difference between desired and actual velocity to a target acceleration
    // @Range: 0.02 1.00
    // @Increment: 0.01
    // @User: Advanced

    // @Param: VELXY_D
    // @DisplayName: Velocity (horizontal) D gain
    // @Description: Velocity (horizontal) D gain.  Corrects short-term changes in velocity
    // @Range: 0.00 1.00
    // @Increment: 0.001
    // @User: Advanced

    // @Param: VELXY_IMAX
    // @DisplayName: Velocity (horizontal) integrator maximum
    // @Description: Velocity (horizontal) integrator maximum.  Constrains the target acceleration that the I gain will output
    // @Range: 0 4500
    // @Increment: 10
    // @Units: cm/s/s
    // @User: Advanced

    // @Param: VELXY_FLTE
    // @DisplayName: Velocity (horizontal) input filter
    // @Description: Velocity (horizontal) input filter.  This filter (in Hz) is applied to the input for P and I terms
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: VELXY_FLTD
    // @DisplayName: Velocity (horizontal) input filter
    // @Description: Velocity (horizontal) input filter.  This filter (in Hz) is applied to the input for D term
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: VELXY_FF
    // @DisplayName: Velocity (horizontal) feed forward gain
    // @Description: Velocity (horizontal) feed forward gain.  Converts the difference between desired velocity to a target acceleration
    // @Range: 0 6
    // @Increment: 0.01
    // @User: Advanced
    /**
     * Horizontal velocity controller (X and Y axes combined in 2D controller)
     * Converts velocity errors in forward/right directions to fin deflection commands
     * Uses AC_PID_2D class for coupled X-Y control with consistent tuning
     * Critical for maintaining desired flight path and rejecting wind disturbances
     * Low gains typical due to blimp's limited control authority and high inertia
     */
    GOBJECT(pid_vel_xy, "VELXY_", AC_PID_2D),

    // @Param: VELZ_P
    // @DisplayName: Velocity (vertical) P gain
    // @Description: Velocity (vertical) P gain.  Converts the difference between desired and actual velocity to a target acceleration
    // @Range: 0.1 6.0
    // @Increment: 0.1
    // @User: Advanced

    // @Param: VELZ_I
    // @DisplayName: Velocity (vertical) I gain
    // @Description: Velocity (vertical) I gain.  Corrects long-term difference between desired and actual velocity to a target acceleration
    // @Range: 0.02 1.00
    // @Increment: 0.01
    // @User: Advanced

    // @Param: VELZ_D
    // @DisplayName: Velocity (vertical) D gain
    // @Description: Velocity (vertical) D gain.  Corrects short-term changes in velocity
    // @Range: 0.00 1.00
    // @Increment: 0.001
    // @User: Advanced

    // @Param: VELZ_IMAX
    // @DisplayName: Velocity (vertical) integrator maximum
    // @Description: Velocity (vertical) integrator maximum.  Constrains the target acceleration that the I gain will output
    // @Range: 0 4500
    // @Increment: 10
    // @Units: cm/s/s
    // @User: Advanced

    // @Param: VELZ_FLTE
    // @DisplayName: Velocity (vertical) input filter
    // @Description: Velocity (vertical) input filter.  This filter (in Hz) is applied to the input for P and I terms
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: VELZ_FLTD
    // @DisplayName: Velocity (vertical) input filter
    // @Description: Velocity (vertical) input filter.  This filter (in Hz) is applied to the input for D term
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: VELZ_FF
    // @DisplayName: Velocity (vertical) feed forward gain
    // @Description: Velocity (vertical) feed forward gain.  Converts the difference between desired velocity to a target acceleration
    // @Range: 0 6
    // @Increment: 0.01
    // @User: Advanced
    /**
     * Vertical velocity controller (Z axis - climb/descent rate)
     * Controls vertical thrust to achieve desired climb or descent rates
     * Must compensate for buoyancy effects and atmospheric pressure changes
     * Critical for altitude hold and smooth altitude transitions
     * Uses AC_PID_Basic for single-axis control with standard PID structure
     */
    GOBJECT(pid_vel_z, "VELZ_", AC_PID_Basic),

    // @Param: VELYAW_P
    // @DisplayName: Velocity (yaw) P gain
    // @Description: Velocity (yaw) P gain.  Converts the difference between desired and actual velocity to a target acceleration
    // @Range: 0.1 6.0
    // @Increment: 0.1
    // @User: Advanced

    // @Param: VELYAW_I
    // @DisplayName: Velocity (yaw) I gain
    // @Description: Velocity (yaw) I gain.  Corrects long-term difference between desired and actual velocity to a target acceleration
    // @Range: 0.02 1.00
    // @Increment: 0.01
    // @User: Advanced

    // @Param: VELYAW_D
    // @DisplayName: Velocity (yaw) D gain
    // @Description: Velocity (yaw) D gain.  Corrects short-term changes in velocity
    // @Range: 0.00 1.00
    // @Increment: 0.001
    // @User: Advanced

    // @Param: VELYAW_IMAX
    // @DisplayName: Velocity (yaw) integrator maximum
    // @Description: Velocity (yaw) integrator maximum.  Constrains the target acceleration that the I gain will output
    // @Range: 0 4500
    // @Increment: 10
    // @Units: cm/s/s
    // @User: Advanced

    // @Param: VELYAW_FLTE
    // @DisplayName: Velocity (yaw) input filter
    // @Description: Velocity (yaw) input filter.  This filter (in Hz) is applied to the input for P and I terms
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: VELYAW_FF
    // @DisplayName: Velocity (yaw) feed forward gain
    // @Description: Velocity (yaw) feed forward gain.  Converts the difference between desired velocity to a target acceleration
    // @Range: 0 6
    // @Increment: 0.01
    // @User: Advanced
    /**
     * Yaw velocity controller (rotation rate around vertical axis)
     * Controls fin deflections to achieve desired yaw rate (turning rate)
     * Must account for blimp's large moment of inertia and aerodynamic coupling
     * Critical for coordinated turns and heading control
     * No D term filter parameter (FLTD) in this controller configuration
     */
    GOBJECT(pid_vel_yaw, "VELYAW_", AC_PID_Basic),

    // POSITION CONTROL SYSTEM - Outer control loop converting position errors to velocity commands

    // @Param: POSXY_P
    // @DisplayName: Position (horizontal) P gain
    // @Description: Position (horizontal) P gain.  Converts the difference between desired and actual position to a target velocity
    // @Range: 0.1 6.0
    // @Increment: 0.1
    // @User: Advanced

    // @Param: POSXY_I
    // @DisplayName: Position (horizontal) I gain
    // @Description: Position (horizontal) I gain.  Corrects long-term difference between desired and actual position to a target velocity
    // @Range: 0.02 1.00
    // @Increment: 0.01
    // @User: Advanced

    // @Param: POSXY_D
    // @DisplayName: Position (horizontal) D gain
    // @Description: Position (horizontal) D gain.  Corrects short-term changes in position
    // @Range: 0.00 1.00
    // @Increment: 0.001
    // @User: Advanced

    // @Param: POSXY_IMAX
    // @DisplayName: Position (horizontal) integrator maximum
    // @Description: Position (horizontal) integrator maximum.  Constrains the target acceleration that the I gain will output
    // @Range: 0 4500
    // @Increment: 10
    // @Units: cm/s/s
    // @User: Advanced

    // @Param: POSXY_FLTE
    // @DisplayName: Position (horizontal) input filter
    // @Description: Position (horizontal) input filter.  This filter (in Hz) is applied to the input for P and I terms
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: POSXY_FLTD
    // @DisplayName: Position (horizontal) input filter
    // @Description: Position (horizontal) input filter.  This filter (in Hz) is applied to the input for D term
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: POSXY_FF
    // @DisplayName: Position (horizontal) feed forward gain
    // @Description: Position (horizontal) feed forward gain.  Converts the difference between desired position to a target velocity
    // @Range: 0 6
    // @Increment: 0.01
    // @User: Advanced
    /**
     * Horizontal position controller (X and Y axes combined in 2D controller)
     * Outer control loop: Converts GPS position errors to velocity commands
     * Output feeds into VELXY_ velocity controller for cascaded control
     * Essential for waypoint navigation, loiter mode, and GPS position hold
     * Uses AC_PID_2D for coupled position control with consistent tuning
     * Lower gains than velocity controller due to longer time constants
     */
    GOBJECT(pid_pos_xy, "POSXY_", AC_PID_2D),

    // @Param: POSZ_P
    // @DisplayName: Position (vertical) P gain
    // @Description: Position (vertical) P gain.  Converts the difference between desired and actual position to a target velocity
    // @Range: 0.1 6.0
    // @Increment: 0.1
    // @User: Advanced

    // @Param: POSZ_I
    // @DisplayName: Position (vertical) I gain
    // @Description: Position (vertical) I gain.  Corrects long-term difference between desired and actual position to a target velocity
    // @Range: 0.02 1.00
    // @Increment: 0.01
    // @User: Advanced

    // @Param: POSZ_D
    // @DisplayName: Position (vertical) D gain
    // @Description: Position (vertical) D gain.  Corrects short-term changes in position
    // @Range: 0.00 1.00
    // @Increment: 0.001
    // @User: Advanced

    // @Param: POSZ_IMAX
    // @DisplayName: Position (vertical) integrator maximum
    // @Description: Position (vertical) integrator maximum.  Constrains the target acceleration that the I gain will output
    // @Range: 0 4500
    // @Increment: 10
    // @Units: cm/s/s
    // @User: Advanced

    // @Param: POSZ_FLTE
    // @DisplayName: Position (vertical) input filter
    // @Description: Position (vertical) input filter.  This filter (in Hz) is applied to the input for P and I terms
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: POSZ_FLTD
    // @DisplayName: Position (vertical) input filter
    // @Description: Position (vertical) input filter.  This filter (in Hz) is applied to the input for D term
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: POSZ_FF
    // @DisplayName: Position (vertical) feed forward gain
    // @Description: Position (vertical) feed forward gain.  Converts the difference between desired position to a target velocity
    // @Range: 0 6
    // @Increment: 0.01
    // @User: Advanced
    /**
     * Vertical position controller (Z axis - altitude control)
     * Outer control loop: Converts altitude errors to climb/descent rate commands
     * Output feeds into VELZ_ velocity controller for cascaded altitude control
     * Essential for altitude hold, waypoint altitude, and landing sequences
     * Must compensate for barometric pressure variations and GPS altitude drift
     */
    GOBJECT(pid_pos_z, "POSZ_", AC_PID_Basic),

    // @Param: POSYAW_P
    // @DisplayName: Position (yaw) axis controller P gain
    // @Description: Position (yaw) axis controller P gain.
    // @Range: 0.0 3.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: POSYAW_I
    // @DisplayName: Position (yaw) axis controller I gain
    // @Description: Position (yaw) axis controller I gain.
    // @Range: 0.0 3.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: POSYAW_IMAX
    // @DisplayName: Position (yaw) axis controller I gain maximum
    // @Description: Position (yaw) axis controller I gain maximum.
    // @Range: 0 4000
    // @Increment: 10
    // @Units: d%
    // @User: Standard

    // @Param: POSYAW_D
    // @DisplayName: Position (yaw) axis controller D gain
    // @Description: Position (yaw) axis controller D gain.
    // @Range: 0.001 0.1
    // @Increment: 0.001
    // @User: Standard

    // @Param: POSYAW_FF
    // @DisplayName: Position (yaw) axis controller feed forward
    // @Description: Position (yaw) axis controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: POSYAW_FLTT
    // @DisplayName: Position (yaw) target frequency filter in Hz
    // @Description: Position (yaw) target frequency filter in Hz
    // @Range: 1 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: POSYAW_FLTE
    // @DisplayName: Position (yaw) error frequency filter in Hz
    // @Description: Position (yaw) error frequency filter in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: POSYAW_FLTD
    // @DisplayName: Position (yaw) derivative input filter in Hz
    // @Description: Position (yaw) derivative input filter in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: POSYAW_SMAX
    // @DisplayName: Yaw slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: POSYAW_PDMX
    // @DisplayName: Position (yaw) axis controller PD sum maximum
    // @Description: Position (yaw) axis controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 4000
    // @Increment: 10
    // @Units: d%
    // @User: Advanced

    // @Param: POSYAW_D_FF
    // @DisplayName: Position (yaw) Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Range: 0 0.1
    // @Increment: 0.001
    // @User: Advanced

    // @Param: POSYAW_NTF
    // @DisplayName: Position (yaw) Target notch filter index
    // @Description: Position (yaw) Target notch filter index
    // @Range: 1 8
    // @User: Advanced

    // @Param: POSYAW_NEF
    // @DisplayName: Position (yaw) Error notch filter index
    // @Description: Position (yaw) Error notch filter index
    // @Range: 1 8
    // @User: Advanced

    /**
     * Yaw position controller (heading/orientation control)
     * Outer control loop: Converts heading errors to yaw rate commands
     * Output feeds into VELYAW_ velocity controller for cascaded heading control
     * Uses advanced AC_PID class with additional features:
     * - Slew rate limiting (SMAX) for smooth heading changes
     * - Notch filtering (NTF, NEF) for vibration rejection
     * - Enhanced derivative filtering and feed-forward terms
     * Critical for maintaining heading during waypoint navigation and wind disturbances
     */
    GOBJECT(pid_pos_yaw, "POSYAW_", AC_PID),

    // @Group:
    // @Path: ../libraries/AP_Vehicle/AP_Vehicle.cpp
    // Common vehicle parameters shared across all ArduPilot vehicle types
    // Provides standardized vehicle identification and behavior parameters
    PARAM_VEHICLE_INFO,

#if HAL_GCS_ENABLED
    // @Group: MAV
    // @Path: ../libraries/GCS_MAVLink/GCS.cpp
    // MAVLink Ground Control Station communication parameters
    // Handles multiple GCS connections, message routing, and protocol configuration
    // Conditional compilation for systems without GCS support (e.g., some embedded targets)
    GOBJECT(_gcs,           "MAV",  GCS),
#endif

    // End of parameter table marker - required by AP_Param framework
    AP_VAREND
};

/**
 * @brief Second-generation parameter table (ParametersG2)
 * 
 * This parameter table provides extended parameter capacity beyond the 256-parameter
 * limit of the original parameter system. It was introduced when the primary parameter
 * space became full due to the addition of new features and capabilities.
 * 
 * ParametersG2 System Design:
 * - Separate parameter namespace allowing unlimited parameters
 * - Integrated into main parameter system through GOBJECT reference
 * - Uses same AP_Param framework for storage and access
 * - No parameter name prefix (empty string in GOBJECT declaration)
 * - Maintains backward compatibility with existing parameter tools
 * 
 * Parameter Migration Strategy:
 * - New parameters added to ParametersG2 to avoid main table disruption
 * - Legacy parameters remain in original locations for compatibility
 * - Parameter conversion system handles transitions between locations
 * - Ground control stations access both parameter sets transparently
 * 
 * Storage Integration:
 * - ParametersG2 parameters stored with separate key space in EEPROM
 * - Same persistence, validation, and versioning as primary parameters
 * - Automatic loading and initialization through constructor
 * - Schema versioning independent of main parameter format version
 * 
 * Usage Guidelines:
 * - Add new parameters to ParametersG2 unless main table modification required
 * - Maintain consistent parameter naming and documentation standards  
 * - Consider parameter grouping and logical organization
 * - Update parameter migration code when moving parameters between tables
 * 
 * @note Parameters in this table accessible without prefix (e.g., "DEV_OPTIONS", not "G2_DEV_OPTIONS")
 * @see ParametersG2 class definition in Parameters.h for member variables
 * @see AP_Param::setup_object_defaults() for initialization details
 */
const AP_Param::GroupInfo ParametersG2::var_info[] = {

    /**
     * DEVELOPMENT AND DEBUGGING PARAMETERS
     * These parameters provide advanced configuration for development and testing.
     */

    // @Param: DEV_OPTIONS
    // @DisplayName: Development options
    // @Description: Bitmask of developer options. The meanings of the bit fields in this parameter may vary at any time. Developers should check the source code for current meaning
    // @Bitmask: 0:Unknown
    // @User: Advanced
    // Developer-only parameter enabling experimental features and debugging options
    // Bit meanings can change between firmware versions - check source code for current definitions
    // Not intended for normal operation - may cause unexpected behavior
    // Used by ArduPilot developers for feature testing and validation
    AP_GROUPINFO("DEV_OPTIONS", 7, ParametersG2, dev_options, 0),

    // Legacy parameter locations - these were moved or removed in firmware evolution
    // 11 was SYSID_ENFORCE - system ID enforcement parameter (deprecated)
    // 12 was AP_Stats - flight statistics parameter (moved to object conversion)

    /**
     * VEHICLE CONFIGURATION PARAMETERS
     * These parameters define fundamental vehicle characteristics and hardware setup.
     */

    // @Param: FRAME_CLASS
    // @DisplayName: Frame Class
    // @Description: Controls major frame class for blimp.
    // @Values: 0:Finnedblimp
    // @User: Standard
    // @RebootRequired: True
    // Defines the fundamental blimp configuration affecting control algorithms and motor layout
    // Currently only supports finned blimp configuration (value 0)
    // Changes require reboot to reinitialize control system and motor assignments
    // Future frame types may include vectored thrust or hybrid configurations
    AP_GROUPINFO("FRAME_CLASS", 15, ParametersG2, frame_class, DEFAULT_FRAME_CLASS),

    /**
     * ACTUATOR AND CONTROL INTERFACE PARAMETERS
     * These parameter groups configure servo and RC input systems.
     */

    // @Group: SERVO
    // @Path: ../libraries/SRV_Channel/SRV_Channels.cpp
    // Servo output channel configuration and mixing for fin control
    // Maps control outputs to physical servo channels with trim and scaling
    // Supports complex servo mixing for multi-axis fin control systems
    AP_SUBGROUPINFO(servo_channels, "SERVO", 16, ParametersG2, SRV_Channels),

    // @Group: RC
    // @Path: ../libraries/RC_Channel/RC_Channels_VarInfo.h
    // Radio control input channel configuration and mapping
    // Defines pilot input channels, trim values, and control ranges
    // Blimp-specific RC channel implementation with appropriate defaults
    AP_SUBGROUPINFO(rc_channels, "RC", 17, ParametersG2, RC_Channels_Blimp),

    // @Param: PILOT_SPEED_DN
    // @DisplayName: Pilot maximum vertical speed descending
    // @Description: The maximum vertical descending velocity the pilot may request in cm/s
    // @Units: cm/s
    // @Range: 50 500
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("PILOT_SPEED_DN", 24, ParametersG2, pilot_speed_dn, 0),

    // 30 was AP_Scripting

    // @Param: FS_VIBE_ENABLE
    // @DisplayName: Vibration Failsafe enable
    // @Description: This enables the vibration failsafe which will use modified altitude estimation and control during high vibrations
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard
    AP_GROUPINFO("FS_VIBE_ENABLE", 35, ParametersG2, fs_vibe_enabled, 1),

    // @Param: FS_OPTIONS
    // @DisplayName: Failsafe options bitmask
    // @Description: Bitmask of additional options for battery, radio, & GCS failsafes. 0 (default) disables all options.
    // @Bitmask: 4:Continue if in pilot controlled modes on GCS failsafe
    // @User: Advanced
    AP_GROUPINFO("FS_OPTIONS", 36, ParametersG2, fs_options, (float)Blimp::FailsafeOption::GCS_CONTINUE_IF_PILOT_CONTROL),

    // @Param: FS_GCS_TIMEOUT
    // @DisplayName: GCS failsafe timeout
    // @Description: Timeout before triggering the GCS failsafe
    // @Units: s
    // @Range: 2 120
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("FS_GCS_TIMEOUT", 42, ParametersG2, fs_gcs_timeout, 5),

    // End of ParametersG2 table marker
    AP_GROUPEND
};

/**
 * @brief ParametersG2 class constructor
 * 
 * Initializes the second-generation parameter object with default values.
 * This constructor is called during vehicle initialization to establish
 * the extended parameter system.
 * 
 * Constructor Responsibilities:
 * - Calls AP_Param::setup_object_defaults() to initialize all parameters
 * - Applies default values defined in the var_info[] table
 * - Prepares parameter storage structures for runtime access
 * - Integrates with main parameter system through object reference
 * 
 * Parameter Initialization Process:
 * 1. AP_Param framework scans var_info[] table for parameter definitions
 * 2. Default values applied to all parameters in the table
 * 3. Parameter metadata (ranges, units, descriptions) registered
 * 4. Storage keys assigned for EEPROM persistence
 * 5. Parameter tree structure established for hierarchical access
 * 
 * Integration with Main Parameter System:
 * - ParametersG2 object referenced in main var_info[] as GOBJECT
 * - Parameters accessible through standard AP_Param interface
 * - Ground control station integration automatic via MAVLink protocol
 * - Same storage persistence and versioning as primary parameters
 * 
 * @note Constructor called once during vehicle startup initialization
 * @note Parameter loading from EEPROM occurs separately in load_parameters()
 * @see AP_Param::setup_object_defaults() for parameter initialization details
 * @see Blimp::load_parameters() for EEPROM loading and migration
 */
ParametersG2::ParametersG2(void)
{
    // Initialize all ParametersG2 parameters with their default values
    // This establishes the parameter structure and applies defaults defined in var_info[]
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Load and migrate vehicle parameters from persistent storage
 * 
 * This function handles the complete parameter loading process for the Blimp vehicle,
 * including EEPROM reading, parameter migration, version compatibility, and integration
 * with the AP_Param framework. It is called once during vehicle initialization to
 * establish the complete parameter configuration.
 * 
 * Parameter Loading Sequence:
 * 1. Load primary parameters with version validation and migration
 * 2. Convert legacy ParametersG2 object references to current structure
 * 3. Convert deprecated class-based parameters to current object structure
 * 4. Convert top-level object parameters to current namespace
 * 5. Set vehicle-specific frame type flags for parameter filtering
 * 6. Migrate legacy MAVLink/GCS parameters to new namespace organization
 * 
 * Version Management:
 * - Uses g.format_version (stored value) vs Parameters::k_format_version (code version)
 * - Automatic parameter migration when format versions differ
 * - Safe handling of parameters from older firmware versions
 * - Forward compatibility for parameters added in newer versions
 * 
 * Parameter Migration System:
 * - Handles parameter namespace changes and reorganization
 * - Converts deprecated parameter names to current equivalents
 * - Maintains backward compatibility with older parameter sets
 * - Automatic parameter value preservation during migrations
 * 
 * Storage Integration:
 * - Reads parameters from EEPROM/Flash memory with validation
 * - Handles storage corruption and missing parameter recovery
 * - Applies default values for parameters not found in storage
 * - Manages parameter storage layout changes between firmware versions
 * 
 * @note This function must complete successfully for vehicle operation
 * @note Parameter migration is automatic and preserves user configuration
 * @see AP_Vehicle::load_parameters() for base parameter loading
 * @see AP_Param conversion functions for migration implementation
 */
void Blimp::load_parameters(void)
{
    /**
     * PRIMARY PARAMETER LOADING
     * Load main parameter table with version validation and automatic migration
     */
    
    // Load primary parameters from EEPROM with version checking and migration
    // g.format_version: Version stored in EEPROM (actual parameter format)
    // Parameters::k_format_version: Expected version from code (current format)
    // If versions differ, automatic migration occurs to preserve user settings
    AP_Vehicle::load_parameters(g.format_version, Parameters::k_format_version);

    /**
     * PARAMETERSG2 OBJECT MIGRATION
     * Convert parameters that were moved from ParametersG2 to standalone objects
     */
    
    // Define object conversions for parameters that were moved out of ParametersG2
    // This migration preserves user settings when parameters are reorganized
    static const AP_Param::G2ObjectConversion g2_conversions[] {
#if AP_STATS_ENABLED
    // PARAMETER_CONVERSION - Added: Jan-2024 for Copter-4.6
    // Flight statistics parameters moved from ParametersG2 slot 12 to standalone object
    // Preserves statistical data collection settings across firmware updates
        { &stats, stats.var_info, 12 },
#endif
#if AP_SCRIPTING_ENABLED
    // PARAMETER_CONVERSION - Added: Jan-2024 for Copter-4.6
    // Lua scripting parameters moved from ParametersG2 slot 30 to standalone object
    // Maintains user scripting configuration when feature organization changes
        { &scripting, scripting.var_info, 30 },
#endif
    };
    
    // Execute ParametersG2 object conversion with automatic parameter preservation
    // Converts parameters from old ParametersG2 locations to new object locations
    AP_Param::convert_g2_objects(&g2, g2_conversions, ARRAY_SIZE(g2_conversions));

    /**
     * CLASS-BASED PARAMETER MIGRATION
     * Convert parameters that were moved from main parameter table to object structure
     */
    
    // PARAMETER_CONVERSION - Added: Feb-2024
#if HAL_LOGGING_ENABLED
    // Convert legacy logger parameters from main table to dedicated logger object
    // k_param_logger: Original key in main parameter enumeration
    // &logger: Target object for converted parameters
    // logger.var_info: Parameter table for logger object
    // 0: Starting offset for parameter conversion
    // true: Enable parameter preservation during conversion
    AP_Param::convert_class(g.k_param_logger, &logger, logger.var_info, 0, true);
#endif

    /**
     * TOP-LEVEL OBJECT PARAMETER MIGRATION
     * Convert parameters that were moved to new top-level object organization
     */
    
    // Define top-level object conversions for major parameter reorganizations
    static const AP_Param::TopLevelObjectConversion toplevel_conversions[] {
#if AP_SERIALMANAGER_ENABLED
        // PARAMETER_CONVERSION - Added: Feb-2024
        // Serial port manager parameters moved from legacy location to dedicated object
        // Preserves serial port configuration including baud rates, protocols, and options
        { &serial_manager, serial_manager.var_info, Parameters::k_param_serial_manager_old },
#endif
    };

    // Execute top-level parameter conversions with automatic parameter preservation
    // Handles major parameter reorganizations while maintaining user configuration
    AP_Param::convert_toplevel_objects(toplevel_conversions, ARRAY_SIZE(toplevel_conversions));

    /**
     * VEHICLE-SPECIFIC FRAME TYPE CONFIGURATION
     * Set parameter filtering flags for vehicle-specific parameters
     */
    
    // Configure AP_Param framework for Blimp-specific parameter filtering
    // Enables parameter visibility filtering in ground control stations
    // Only parameters marked for Blimp frame type will be visible/editable
    // Prevents configuration errors from parameters not applicable to blimps
    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_BLIMP);

#if HAL_GCS_ENABLED
    /**
     * MAVLINK/GCS PARAMETER NAMESPACE MIGRATION
     * Convert legacy GCS parameters to new MAV_ prefixed namespace
     */
    
    // Move parameters into new MAV_ parameter namespace
    // PARAMETER_CONVERSION - Added: Mar-2025 for ArduPilot-4.7
    // This migration organizes GCS and MAVLink parameters under consistent naming
    {
        // Define parameter conversions from old locations to new MAV_ namespace
        static const AP_Param::ConversionInfo gcs_conversion_info[] {
            // Convert system identification parameters
            { Parameters::k_param_sysid_this_mav_old, 0, AP_PARAM_INT16,  "MAV_SYSID" },
            { Parameters::k_param_sysid_my_gcs_old, 0, AP_PARAM_INT16, "MAV_GCS_SYSID" },
            
            // Convert GCS behavior options (from ParametersG2 slot 11)
            { Parameters::k_param_g2,  11, AP_PARAM_INT8, "MAV_OPTIONS" },
            
            // Convert telemetry delay parameter
            { Parameters::k_param_telem_delay_old,  0, AP_PARAM_INT8, "MAV_TELEM_DELAY" },
        };
        
        // Execute parameter conversion with automatic value preservation
        // Users retain their GCS configuration with improved parameter organization
        AP_Param::convert_old_parameters(&gcs_conversion_info[0], ARRAY_SIZE(gcs_conversion_info));
    }
#endif  // HAL_GCS_ENABLED

    /**
     * PARAMETER LOADING COMPLETION
     * 
     * At this point, all parameters have been loaded from EEPROM and migrated
     * to their current locations. The vehicle now has access to complete
     * configuration including:
     * 
     * - All scalar parameters from main table with current values
     * - All library object parameters with their configurations
     * - ParametersG2 extended parameters with defaults or loaded values
     * - Migrated parameters in their new locations with preserved values
     * - Vehicle-specific parameter visibility based on frame type
     * 
     * The parameter system is now ready for:
     * - Runtime parameter access via AP_Param::find()
     * - Ground control station parameter operations via MAVLink
     * - Parameter validation and range checking
     * - Dynamic parameter updates with immediate persistence
     * 
     * Next Steps in Vehicle Initialization:
     * - Parameter validation and range checking by individual subsystems
     * - Hardware initialization based on parameter configuration
     * - Sensor calibration using stored parameter values
     * - Control system initialization with tuned PID parameters
     */
}
