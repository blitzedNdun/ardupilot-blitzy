/**
 * @file vehicle_integration.cpp
 * @brief Comprehensive examples showing AP_Param integration into ArduPilot vehicle modules
 * 
 * @details This file demonstrates complete vehicle parameter integration patterns used
 *          throughout the ArduPilot system, including parameter table setup, initialization
 *          sequences, and integration with the AP_Vehicle base class. These examples are
 *          based on the actual implementation patterns from ArduCopter, ArduPlane, and
 *          other vehicle types.
 * 
 * @section integration_overview Parameter Integration Overview
 * 
 * Vehicle parameter integration involves several key components:
 * - Parameter table definition using AP_GROUPINFO_* macros
 * - Parameter initialization in setup() methods
 * - Default parameter loading from files and ROMFS
 * - Parameter validation in pre-arm checks
 * - Ground control station synchronization
 * - Factory reset and recovery procedures
 * 
 * @section modern_vs_legacy Modern vs Legacy Parameter Patterns
 * 
 * Modern ArduPilot (v4.0+) uses these patterns:
 * - AP_GROUPINFO() for basic parameter definition
 * - AP_SUBGROUPINFO() for nested parameter groups
 * - AP_SUBGROUPEXTENSION() for parameter table extensions
 * - Parameters class with ParametersG2 extension for large parameter sets
 * 
 * Legacy patterns (pre-v4.0) included:
 * - GSCALAR() macro for scalar parameters (now use AP_GROUPINFO)
 * - GGROUP() macro for grouped parameters (now use AP_SUBGROUPINFO)  
 * - GOBJECT() macro for object parameters (now use AP_SUBGROUPINFO)
 * 
 * @warning This file is for documentation and examples only - do not compile directly
 * 
 * @author ArduPilot Development Team
 * @version 4.5+ (current implementation patterns)
 * 
 * @see libraries/AP_Param/AP_Param.h for core parameter system documentation
 * @see ArduCopter/Parameters.h for real-world parameter table examples
 * @see ArduPlane/Parameters.h for fixed-wing specific parameter patterns
 */

#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Motors/AP_Motors.h>
#include <AC_AttitudeControl/AC_AttitudeControl.h>
#include <AC_PosControl/AC_PosControl.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_Mission/AP_Mission.h>
#include <AP_Rally/AP_Rally.h>
#include <AC_Fence/AC_Fence.h>
#include <GCS_MAVLink/GCS.h>

// =============================================================================
// SECTION 1: BASIC VEHICLE PARAMETER CLASS STRUCTURE
// =============================================================================

/**
 * @class ExampleVehicleParameters
 * @brief Example vehicle parameter class demonstrating complete parameter integration
 * 
 * @details This class demonstrates the standard ArduPilot pattern for vehicle parameter
 *          organization, including parameter enumeration, parameter table definition,
 *          and integration with the broader parameter system.
 * 
 *          The class follows the established ArduPilot patterns used in ArduCopter,
 *          ArduPlane, and other vehicle types with proper parameter versioning,
 *          hierarchical organization, and extensibility for future growth.
 */
class ExampleVehicleParameters {
public:
    
    /**
     * @brief Parameter format version for EEPROM compatibility
     * 
     * @details This version number is critical for parameter system operation.
     *          It determines whether existing EEPROM parameter data is considered
     *          valid and compatible with the current firmware version.
     * 
     *          **When to Increment the Format Version:**
     *          - Parameter enumeration values change (k_param_* changes)
     *          - Parameter meaning or interpretation changes significantly
     *          - Parameter storage format changes
     * 
     *          **When NOT to Increment:**
     *          - Adding new parameters (usually safe without version change)
     *          - Changing parameter default values
     *          - Adding new parameter flags or metadata
     * 
     * @warning Incrementing this value forces all users to reload their parameters.
     *          This should be an extremely rare occurrence to avoid user disruption.
     * 
     * Source: Based on ArduCopter/Parameters.h:k_format_version pattern
     */
    static const uint16_t k_format_version = 120;

    /**
     * @brief Parameter key enumeration for EEPROM storage identification
     * 
     * @details This enumeration assigns unique numerical identifiers to each parameter
     *          or parameter group for persistent storage in EEPROM. The AP_Param system
     *          uses these keys to locate and retrieve stored parameter values.
     * 
     *          **Critical Design Rules:**
     *          - Each key must be unique within the vehicle
     *          - Keys should never be reused or changed once released
     *          - Gap ranges allow for logical grouping and future expansion
     *          - Deprecated keys should be marked but never removed
     * 
     * @warning Changing key values breaks EEPROM parameter compatibility.
     *          Users will lose their stored parameter values if keys change.
     * 
     * Source: Pattern from ArduCopter/Parameters.h enum structure
     */
    enum {
        // Layout version - always key zero for all vehicle types
        k_param_format_version = 0,
        
        // Core vehicle parameters (1-20)
        k_param_scheduler = 1,
        k_param_ins,                    // Inertial sensor system
        k_param_ahrs,                   // Attitude and heading reference  
        k_param_barometer,              // Barometric pressure sensors
        k_param_gps,                    // GPS/GNSS receivers
        k_param_compass,                // Compass/magnetometer sensors
        k_param_battery,                // Battery monitoring system
        k_param_motors,                 // Motor control and mixing
        k_param_attitude_control,       // Attitude control loops
        k_param_pos_control,           // Position control system
        
        // Communication systems (21-40)
        k_param_serial_manager = 21,    // Serial port configuration
        k_param_gcs,                    // Ground control station settings
        k_param_telemetry,              // Telemetry radio configuration
        k_param_logger,                 // Data logging parameters
        k_param_notify,                 // LED and buzzer notifications
        
        // Navigation and mission systems (41-60)  
        k_param_mission = 41,           // Mission waypoint storage
        k_param_rally,                  // Rally point system
        k_param_fence,                  // Geofencing system
        k_param_terrain,                // Terrain following database
        k_param_avoidance,              // Obstacle avoidance system
        
        // Vehicle-specific configuration (61-100)
        k_param_flight_mode_1 = 61,     // Flight mode switch positions
        k_param_flight_mode_2,
        k_param_flight_mode_3,
        k_param_flight_mode_4,
        k_param_flight_mode_5,
        k_param_flight_mode_6,
        k_param_simple_modes,           // Simple mode configuration
        k_param_flight_mode_chan,       // Mode selection channel
        k_param_initial_mode,           // Startup flight mode
        
        // Performance and tuning parameters (101-140)
        k_param_pilot_speed_up = 101,   // Maximum climb rate
        k_param_pilot_speed_dn,         // Maximum descent rate  
        k_param_pilot_accel_z,          // Vertical acceleration limit
        k_param_land_speed,             // Landing descent rate
        k_param_angle_max,              // Maximum lean angle
        k_param_angle_rate_max,         // Maximum rotation rate
        
        // Safety and failsafe systems (141-180)
        k_param_arming = 141,           // Arming safety checks
        k_param_failsafe_radio,         // Radio signal loss failsafe
        k_param_failsafe_battery,       // Battery voltage failsafe
        k_param_failsafe_gcs,           // Ground station loss failsafe
        k_param_failsafe_ekf,           // Navigation filter failsafe
        k_param_fs_crash_check,         // Crash detection system
        
        // Advanced features and extensions (181-255)
        k_param_g2 = 200,               // Secondary parameter group
        k_param_scripting = 201,        // Lua scripting system
        k_param_can_manager = 202,      // CAN bus device management
        k_param_proximity = 203,        // Proximity sensor system
        k_param_beacon = 204,           // Non-GPS positioning beacon
        k_param_oadatabase = 205,       // Object avoidance database

        // Reserved ranges for future expansion
        // 206-255: Available for new subsystems
        // 256-511: Extended range (9-bit key space)
    };

    // Parameter declarations following ArduPilot standard patterns
    // These demonstrate the type selections and naming conventions
    
    /**
     * @section basic_parameters Basic Vehicle Parameters
     * 
     * @details These parameters demonstrate the standard ArduPilot parameter types
     *          and naming conventions used throughout the vehicle parameter system.
     */
    
    // Flight mode and control parameters
    AP_Int16        format_version;         ///< Parameter format version for EEPROM compatibility
    AP_Int8         flight_mode_1;          ///< Flight mode for switch position 1 (0-255)
    AP_Int8         flight_mode_2;          ///< Flight mode for switch position 2
    AP_Int8         flight_mode_3;          ///< Flight mode for switch position 3
    AP_Int8         flight_mode_4;          ///< Flight mode for switch position 4
    AP_Int8         flight_mode_5;          ///< Flight mode for switch position 5
    AP_Int8         flight_mode_6;          ///< Flight mode for switch position 6
    AP_Int8         simple_modes;           ///< Bitmask for simple mode enabling
    AP_Int8         flight_mode_chan;       ///< RC channel for flight mode switching
    AP_Int8         initial_mode;           ///< Flight mode at system startup
    
    // Performance and safety parameters
    AP_Float        pilot_speed_up;         ///< Maximum pilot-commanded climb rate (cm/s)
    AP_Float        pilot_speed_dn;         ///< Maximum pilot-commanded descent rate (cm/s)
    AP_Float        pilot_accel_z;          ///< Maximum vertical acceleration (cm/s²)
    AP_Float        land_speed;             ///< Automatic landing descent rate (cm/s)
    AP_Int16        angle_max;              ///< Maximum lean angle in centidegrees
    AP_Int16        angle_rate_max;         ///< Maximum rotation rate in degrees/second
    
    // Failsafe configuration parameters
    AP_Int8         failsafe_radio;         ///< Radio failsafe behavior (0=disabled, 1=enabled)
    AP_Int8         failsafe_battery;       ///< Battery failsafe behavior (0=disabled, 1=enabled, 2=land)
    AP_Int8         failsafe_gcs;           ///< GCS communication failsafe behavior
    AP_Float        failsafe_ekf_thresh;    ///< EKF error threshold for navigation failsafe
    AP_Int8         fs_crash_check;         ///< Crash detection enable/disable flag
    
    // Data logging and telemetry parameters
    AP_Int32        log_bitmask;            ///< Bitmask controlling which data types to log
    AP_Int8         telem_delay;            ///< Delay before telemetry transmission starts (seconds)
    
    /**
     * @brief Default constructor initializing all parameters
     * 
     * @details Constructor that initializes parameter objects but does not set
     *          default values. Default values are established through the parameter
     *          table definition using AP_GROUPINFO macros.
     * 
     *          The parameter system will automatically apply defaults during
     *          AP_Param::setup_object_defaults() called from the vehicle setup.
     * 
     * Source: Pattern from ArduCopter/Parameters.h constructor
     */
    ExampleVehicleParameters() {}
};

/**
 * @class ExampleVehicleParametersG2  
 * @brief Extended parameter group for additional vehicle parameters
 * 
 * @details This class demonstrates the ArduPilot pattern for extending parameter
 *          tables beyond the 255-parameter limit using secondary parameter groups.
 *          This approach is used when the primary parameter table approaches capacity
 *          or when logically grouping advanced features separately from core parameters.
 * 
 *          The G2 pattern is used throughout ArduPilot for managing parameter table
 *          growth while maintaining backward compatibility with existing parameter
 *          storage and ground control station integration.
 * 
 * Source: Based on ArduCopter/Parameters.h ParametersG2 class pattern
 */
class ExampleVehicleParametersG2 {
public:
    /**
     * @brief Constructor for secondary parameter group
     * 
     * @details Initializes the secondary parameter group with an unused integer
     *          to simplify constructor syntax in the face of conditional compilation
     *          and optional features that may not be available on all platforms.
     */
    ExampleVehicleParametersG2(void);

    // Parameter table definitions for secondary group
    static const struct AP_Param::GroupInfo var_info[];
    static const struct AP_Param::GroupInfo var_info2[];  // Additional extension if needed

    // Advanced navigation parameters
    AP_Float        wp_navalt_min;          ///< Minimum altitude for waypoint navigation (meters)
    AP_Float        guided_timeout;         ///< Timeout for guided mode commands (seconds)
    AP_Int32        auto_options;           ///< Bitmask for AUTO mode behavior options
    AP_Int32        guided_options;         ///< Bitmask for GUIDED mode behavior options

    // Extended safety and monitoring parameters  
    AP_Float        fs_gcs_timeout;         ///< GCS communication timeout threshold (seconds)
    AP_Int8         fs_vibe_enabled;        ///< Vibration failsafe enable/disable
    AP_Int32        fs_options;             ///< Extended failsafe option bitmask
    AP_Float        fs_ekf_filt_hz;         ///< EKF variance filter cutoff frequency

    // Advanced flight control parameters
    AP_Float        takeoff_throttle_slew_time;  ///< Throttle ramp time during takeoff (seconds)  
    AP_Float        takeoff_throttle_max;   ///< Maximum throttle during takeoff (0.0-1.0)
    AP_Float        surftrak_tc;            ///< Surface tracking time constant
    AP_Int8         surftrak_mode;          ///< Surface tracking mode selector

    // Optional advanced subsystems (conditionally compiled)
#if AP_BEACON_ENABLED
    AP_Beacon       beacon;                 ///< Non-GPS positioning beacon system
#endif

#if HAL_PROXIMITY_ENABLED  
    AP_Proximity    proximity;             ///< Proximity sensor system for obstacle avoidance
#endif

#if AP_SCRIPTING_ENABLED
    AP_Scripting    scripting;             ///< Lua scripting engine parameters
#endif

#if MODE_SMARTRTL_ENABLED
    AP_SmartRTL     smart_rtl;             ///< Smart return-to-launch path planning
#endif

    // Vehicle-specific control channel groups
    RC_Channels     rc_channels;            ///< RC input channel configuration and mapping
    SRV_Channels    servo_channels;         ///< Servo output channel configuration and limits

    // Placeholder for constructor simplification
    uint8_t         unused_integer;         ///< Unused parameter for constructor syntax
};

// =============================================================================
// SECTION 2: PARAMETER TABLE DEFINITION
// =============================================================================

/**
 * @brief Primary parameter table definition for the example vehicle
 * 
 * @details This table demonstrates the complete ArduPilot parameter table format
 *          using modern AP_GROUPINFO_* macros. Each entry defines a parameter's
 *          name, storage location, default value, and behavioral flags.
 * 
 *          The table structure follows established ArduPilot patterns with proper
 *          parameter indexing, type specification, and integration with subsystems.
 * 
 * @section table_organization Parameter Table Organization
 * 
 * The table is organized into logical sections:
 * - Format version and core identification (always first)
 * - Basic vehicle configuration parameters
 * - Advanced subsystem parameter groups
 * - Extension groups and optional features
 * 
 * @section naming_conventions Parameter Naming Conventions
 * 
 * Parameter names follow ArduPilot standards:
 * - ALL_CAPS with underscores for separation
 * - Prefixes indicate subsystem (e.g., "FLTMODE_" for flight modes)
 * - Suffixes indicate units or type (e.g., "_MAX", "_MIN", "_RATE")
 * 
 * @warning Parameter indices must never change once released to maintain
 *          EEPROM storage compatibility across firmware versions
 * 
 * Source: Based on actual ArduCopter and ArduPlane parameter table patterns
 */
const AP_Param::GroupInfo ExampleVehicleParameters::var_info[] = {
    
    // Format version must always be first parameter (index 0)
    AP_GROUPINFO("FORMAT_VERSION", 0, ExampleVehicleParameters, format_version, k_format_version),

    // Flight mode configuration parameters (indices 1-10)
    AP_GROUPINFO("FLTMODE1", 1, ExampleVehicleParameters, flight_mode_1, 0),    // Stabilize mode default
    AP_GROUPINFO("FLTMODE2", 2, ExampleVehicleParameters, flight_mode_2, 2),    // Alt Hold mode default
    AP_GROUPINFO("FLTMODE3", 3, ExampleVehicleParameters, flight_mode_3, 3),    // Auto mode default
    AP_GROUPINFO("FLTMODE4", 4, ExampleVehicleParameters, flight_mode_4, 4),    // Guided mode default
    AP_GROUPINFO("FLTMODE5", 5, ExampleVehicleParameters, flight_mode_5, 5),    // Loiter mode default
    AP_GROUPINFO("FLTMODE6", 6, ExampleVehicleParameters, flight_mode_6, 6),    // RTL mode default
    AP_GROUPINFO("SIMPLE", 7, ExampleVehicleParameters, simple_modes, 0),       // Simple modes disabled
    AP_GROUPINFO("FLTMODE_CH", 8, ExampleVehicleParameters, flight_mode_chan, 5), // Channel 5 default
    AP_GROUPINFO("INITIAL_MODE", 9, ExampleVehicleParameters, initial_mode, 0),  // Stabilize at startup
    
    // Performance and control limit parameters (indices 11-20)
    AP_GROUPINFO("PILOT_SPEED_UP", 11, ExampleVehicleParameters, pilot_speed_up, 250.0f),     // 2.5 m/s climb
    AP_GROUPINFO("PILOT_SPEED_DN", 12, ExampleVehicleParameters, pilot_speed_dn, 150.0f),     // 1.5 m/s descent  
    AP_GROUPINFO("PILOT_ACCEL_Z", 13, ExampleVehicleParameters, pilot_accel_z, 250.0f),       // 2.5 m/s² accel
    AP_GROUPINFO("LAND_SPEED", 14, ExampleVehicleParameters, land_speed, 50.0f),              // 0.5 m/s landing
    AP_GROUPINFO("ANGLE_MAX", 15, ExampleVehicleParameters, angle_max, 3000),                 // 30 degree max lean
    AP_GROUPINFO("ANGLE_RATE_MAX", 16, ExampleVehicleParameters, angle_rate_max, 200),        // 200 deg/s max rate
    
    // Failsafe system configuration parameters (indices 21-30)
    AP_GROUPINFO("FS_RADIO_ENABLE", 21, ExampleVehicleParameters, failsafe_radio, 1),         // Radio failsafe enabled
    AP_GROUPINFO("FS_BATT_ENABLE", 22, ExampleVehicleParameters, failsafe_battery, 1),        // Battery failsafe enabled
    AP_GROUPINFO("FS_GCS_ENABLE", 23, ExampleVehicleParameters, failsafe_gcs, 1),             // GCS failsafe enabled
    AP_GROUPINFO("FS_EKF_THRESH", 24, ExampleVehicleParameters, failsafe_ekf_thresh, 0.8f),   // EKF error threshold
    AP_GROUPINFO("FS_CRASH_CHECK", 25, ExampleVehicleParameters, fs_crash_check, 1),          // Crash detection enabled
    
    // Data logging and telemetry parameters (indices 31-35)
    AP_GROUPINFO("LOG_BITMASK", 31, ExampleVehicleParameters, log_bitmask, 65535),            // Log most data types
    AP_GROUPINFO("TELEM_DELAY", 32, ExampleVehicleParameters, telem_delay, 0),                // No telemetry delay
    
    // Major subsystem parameter groups - these reference separate parameter tables
    // Each subsystem manages its own parameter table with hierarchical organization
    
    // Core sensor and navigation subsystems (indices 40-50)
    AP_SUBGROUPINFO(ins, "INS_", 40, ExampleVehicleParameters, AP_InertialSensor),            // Inertial sensors
    AP_SUBGROUPINFO(ahrs, "AHRS_", 41, ExampleVehicleParameters, AP_AHRS),                    // Attitude reference
    AP_SUBGROUPINFO(barometer, "BARO_", 42, ExampleVehicleParameters, AP_Baro),               // Barometric sensors
    AP_SUBGROUPINFO(gps, "GPS_", 43, ExampleVehicleParameters, AP_GPS),                       // GPS receivers
    AP_SUBGROUPINFO(compass, "COMPASS_", 44, ExampleVehicleParameters, AP_Compass),           // Magnetometers
    
    // Power and motor control subsystems (indices 51-55)
    AP_SUBGROUPINFO(battery, "BATT_", 51, ExampleVehicleParameters, AP_BattMonitor),          // Battery monitoring
    AP_SUBGROUPINFO(motors, "MOT_", 52, ExampleVehicleParameters, AP_Motors),                 // Motor control
    
    // Flight control subsystems (indices 56-60)  
    AP_SUBGROUPINFO(attitude_control, "ATC_", 56, ExampleVehicleParameters, AC_AttitudeControl), // Attitude control
    AP_SUBGROUPINFO(pos_control, "PSC_", 57, ExampleVehicleParameters, AC_PosControl),        // Position control
    
    // Communication and logging subsystems (indices 61-70)
    AP_SUBGROUPINFO(serial_manager, "SERIAL", 61, ExampleVehicleParameters, AP_SerialManager), // Serial ports
    AP_SUBGROUPINFO(gcs_chan, "GCS_", 62, ExampleVehicleParameters, GCS_MAVLINK),             // Ground control
    AP_SUBGROUPINFO(logger, "LOG_", 63, ExampleVehicleParameters, AP_Logger),                 // Data logging
    AP_SUBGROUPINFO(notify, "NTF_", 64, ExampleVehicleParameters, AP_Notify),                 // Notifications
    
    // Navigation and mission subsystems (indices 71-80)
    AP_SUBGROUPINFO(mission, "MIS_", 71, ExampleVehicleParameters, AP_Mission),               // Mission waypoints
    AP_SUBGROUPINFO(rally, "RALLY_", 72, ExampleVehicleParameters, AP_Rally),                 // Rally points
    AP_SUBGROUPINFO(fence, "FENCE_", 73, ExampleVehicleParameters, AC_Fence),                 // Geofencing
    
    // Extended parameter group (must be near end of table)
    AP_SUBGROUPINFO(g2, "", 254, ExampleVehicleParameters, ExampleVehicleParametersG2),       // Extended parameters
    
    // Table terminator - must always be last entry
    AP_GROUPEND
};

/**
 * @brief Secondary parameter table for extended vehicle parameters
 * 
 * @details This table demonstrates the ArduPilot pattern for parameter table
 *          extension when the primary table approaches the 255-parameter limit.
 *          The G2 (Group 2) pattern provides organized expansion while maintaining
 *          backward compatibility and logical parameter organization.
 * 
 * Source: Based on ArduCopter ParametersG2::var_info structure
 */
const AP_Param::GroupInfo ExampleVehicleParametersG2::var_info[] = {
    
    // Advanced navigation parameters (indices 1-10)
    AP_GROUPINFO("WP_NAVALT_MIN", 1, ExampleVehicleParametersG2, wp_navalt_min, 0.0f),        // Ground level waypoint navigation
    AP_GROUPINFO("GUIDED_TIMEOUT", 2, ExampleVehicleParametersG2, guided_timeout, 3.0f),      // 3 second guided timeout
    AP_GROUPINFO("AUTO_OPTIONS", 3, ExampleVehicleParametersG2, auto_options, 0),             // Default auto options
    AP_GROUPINFO("GUID_OPTIONS", 4, ExampleVehicleParametersG2, guided_options, 0),           // Default guided options
    
    // Extended failsafe parameters (indices 11-20)  
    AP_GROUPINFO("FS_GCS_TIMEOUT", 11, ExampleVehicleParametersG2, fs_gcs_timeout, 5.0f),     // 5 second GCS timeout
    AP_GROUPINFO("FS_VIBE_ENABLE", 12, ExampleVehicleParametersG2, fs_vibe_enabled, 1),       // Vibration failsafe enabled
    AP_GROUPINFO("FS_OPTIONS", 13, ExampleVehicleParametersG2, fs_options, 0),                // Default failsafe options
    AP_GROUPINFO("FS_EKF_FILT", 14, ExampleVehicleParametersG2, fs_ekf_filt_hz, 5.0f),        // 5 Hz EKF filter
    
    // Advanced control parameters (indices 21-30)
    AP_GROUPINFO("TKOFF_THR_SLEW", 21, ExampleVehicleParametersG2, takeoff_throttle_slew_time, 2.0f), // 2s throttle ramp
    AP_GROUPINFO("TKOFF_THR_MAX", 22, ExampleVehicleParametersG2, takeoff_throttle_max, 1.0f),        // 100% max throttle
    AP_GROUPINFO("SURFTRAK_TC", 23, ExampleVehicleParametersG2, surftrak_tc, 1.0f),                  // 1s surface tracking
    AP_GROUPINFO("SURFTRAK_MODE", 24, ExampleVehicleParametersG2, surftrak_mode, 0),                 // Surface tracking disabled
    
    // Optional advanced subsystem groups (conditionally compiled)
#if AP_BEACON_ENABLED
    AP_SUBGROUPINFO(beacon, "BCN", 31, ExampleVehicleParametersG2, AP_Beacon),                // Positioning beacons
#endif

#if HAL_PROXIMITY_ENABLED
    AP_SUBGROUPINFO(proximity, "PRX", 32, ExampleVehicleParametersG2, AP_Proximity),          // Proximity sensors
#endif

#if AP_SCRIPTING_ENABLED  
    AP_SUBGROUPINFO(scripting, "SCR_", 33, ExampleVehicleParametersG2, AP_Scripting),         // Lua scripting
#endif

#if MODE_SMARTRTL_ENABLED
    AP_SUBGROUPINFO(smart_rtl, "SRTL_", 34, ExampleVehicleParametersG2, AP_SmartRTL),         // Smart RTL
#endif

    // Control channel configuration groups (indices 41-50)
    AP_SUBGROUPINFO(rc_channels, "RC", 41, ExampleVehicleParametersG2, RC_Channels),          // RC input channels
    AP_SUBGROUPINFO(servo_channels, "SERVO", 42, ExampleVehicleParametersG2, SRV_Channels),   // Servo output channels

    // Table terminator
    AP_GROUPEND
};

// Optional additional extension table if parameter count grows further
const AP_Param::GroupInfo ExampleVehicleParametersG2::var_info2[] = {
    // Future parameters would go here when var_info table approaches capacity
    // This demonstrates the extensibility pattern for large parameter sets
    
    AP_GROUPEND  // Terminator for empty extension table
};

// =============================================================================
// SECTION 3: VEHICLE CLASS INTEGRATION WITH AP_VEHICLE BASE CLASS  
// =============================================================================

/**
 * @class ExampleVehicle
 * @brief Example vehicle class demonstrating complete AP_Vehicle integration
 * 
 * @details This class demonstrates the complete pattern for integrating vehicle
 *          parameters with the AP_Vehicle base class, including initialization
 *          sequences, parameter loading procedures, and ground control station
 *          integration following actual ArduPilot vehicle implementation patterns.
 * 
 * Source: Integration patterns based on ArduCopter, ArduPlane, and Rover main classes
 */
class ExampleVehicle : public AP_Vehicle {
public:
    
    /**
     * @brief Constructor establishing vehicle parameter integration
     * 
     * @details The constructor performs critical parameter system integration
     *          including setup of object defaults and singleton registration.
     *          This follows the established ArduPilot pattern for vehicle
     *          parameter system initialization.
     */
    ExampleVehicle() : AP_Vehicle() {
        // Initialize parameter system for this vehicle instance
        // This must be called during construction to establish parameter defaults
        AP_Param::setup_object_defaults(this, var_info);
    }

    // Vehicle-specific parameter groups
    ExampleVehicleParameters g;          ///< Primary parameter group
    ExampleVehicleParametersG2 g2;       ///< Extended parameter group

    // Core AP_Vehicle virtual method implementations
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override;
    uint8_t get_mode() const override;
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, uint8_t &task_count, uint32_t &log_bit) override;

    // Vehicle initialization and setup methods
    void init_ardupilot(void);           ///< Vehicle-specific initialization
    void setup(void);                    ///< Main setup entry point
    void loop(void);                     ///< Main execution loop

    // Parameter system integration methods
    void load_parameters(void);          ///< Load parameters from all sources
    void init_rc(void);                  ///< Initialize RC input based on parameters
    void init_barometer(void);           ///< Initialize barometer with parameters
    void init_compass(void);             ///< Initialize compass with parameters
    void init_gps(void);                 ///< Initialize GPS with parameters
    void init_motors(void);              ///< Initialize motor mixing with parameters
    
    // Parameter validation and safety methods
    void pre_arm_checks(bool display_failure);  ///< Comprehensive pre-arm parameter validation
    bool arming_checks_enabled(void) const;     ///< Check if arming checks are enabled via parameters
    void parameter_check_all(void);             ///< Validate all parameters for consistency
    
    // Parameter reset and recovery methods
    void reset_parameters_to_defaults(void);    ///< Factory reset all parameters
    void reset_control_tuning(void);            ///< Reset only control tuning parameters
    void load_default_parameter_file(void);     ///< Load parameters from default file

private:
    // Current vehicle state
    uint8_t control_mode;                ///< Current active flight mode
    ModeReason control_mode_reason;      ///< Reason for current mode

    // Parameter system integration helpers
    void setup_parameter_defaults(void); ///< Apply vehicle-specific parameter defaults
    void validate_parameter_ranges(void); ///< Validate parameter ranges and consistency
    bool load_parameters_from_eeprom(void); ///< Load stored parameters from EEPROM
    void save_critical_parameters(void); ///< Save critical parameters to persistent storage
};

// Vehicle parameter table - this connects the vehicle class to the parameter system
const AP_Param::Info ExampleVehicle::var_info[] = {
    
    // Vehicle parameter groups with proper object offsets
    // The AP_VAROFFSET macro calculates memory offsets for parameter storage
    
    // Primary parameter group
    AP_SUBGROUPINFO(g, "", 0, ExampleVehicle, ExampleVehicleParameters),
    
    // Extended parameter group  
    AP_SUBGROUPINFO(g2, "G2_", 1, ExampleVehicle, ExampleVehicleParametersG2),
    
    // Common AP_Vehicle parameter groups inherited from base class
    // These provide standard parameters shared across all vehicle types
    AP_SUBGROUPVARPTR(ahrs, "AHRS_", 2, ExampleVehicle, _ahrs_navekf),
    AP_SUBGROUPVARPTR(ins, "INS_", 3, ExampleVehicle, _ins),
    AP_SUBGROUPINFO(barometer, "BARO_", 4, ExampleVehicle, AP_Baro),
    AP_SUBGROUPINFO(gps, "GPS_", 5, ExampleVehicle, AP_GPS),
    AP_SUBGROUPINFO(compass, "COMPASS_", 6, ExampleVehicle, AP_Compass),
    AP_SUBGROUPINFO(battery, "BATT_", 7, ExampleVehicle, AP_BattMonitor),
    AP_SUBGROUPINFO(serial_manager, "SERIAL", 8, ExampleVehicle, AP_SerialManager),
    AP_SUBGROUPINFO(gcs_chan, "GCS_", 9, ExampleVehicle, GCS_MAVLINK),
    AP_SUBGROUPINFO(mission, "MIS_", 10, ExampleVehicle, AP_Mission),
    AP_SUBGROUPINFO(rally, "RALLY_", 11, ExampleVehicle, AP_Rally),
    AP_SUBGROUPINFO(fence, "FENCE_", 12, ExampleVehicle, AC_Fence),
    AP_SUBGROUPINFO(logger, "LOG_", 13, ExampleVehicle, AP_Logger),
    AP_SUBGROUPINFO(notify, "NTF_", 14, ExampleVehicle, AP_Notify),
    
    // Table terminator
    AP_GROUPEND
};

// =============================================================================
// SECTION 4: PARAMETER INITIALIZATION AND SETUP PROCEDURES
// =============================================================================

/**
 * @brief Main vehicle setup procedure with parameter system integration
 * 
 * @details This method demonstrates the complete ArduPilot vehicle setup sequence
 *          including parameter system initialization, default loading, and subsystem
 *          configuration based on parameter values. This follows the established
 *          pattern used throughout ArduPilot vehicle types.
 * 
 * Source: Based on ArduCopter::setup() and similar vehicle setup methods
 */
void ExampleVehicle::setup(void) {
    
    // Initialize HAL and basic systems first
    hal.console->printf("ArduPilot Example Vehicle v4.5.0\n");
    
    // Load parameter system and defaults - this must occur very early
    load_parameters();
    
    // Initialize logger early for debugging and diagnostics
    logger.setVehicle_Startup_Writer(
        FUNCTOR_BIND(&ExampleVehicle::Log_Write_Vehicle_Startup_Messages, void)
    );

    // Initialize core sensor systems based on parameter configuration
    init_barometer();
    init_compass(); 
    init_gps();
    
    // Initialize inertial sensor system with parameter-based configuration
    ins.set_log_raw_bit(MASK_LOG_IMU_RAW & g.log_bitmask);
    ins.init(scheduler.get_loop_rate_hz());
    
    // Initialize attitude and heading reference system
    ahrs.init();
    ahrs.set_vehicle_class(AHRS_VEHICLE_COPTER);  // Vehicle-specific AHRS configuration
    
    // Initialize RC input system with parameter-based channel mapping
    init_rc();
    
    // Initialize motor control system with parameter-based mixing configuration  
    init_motors();
    
    // Initialize flight control systems with parameter-based tuning
    attitude_control = new AC_AttitudeControl(ahrs);
    pos_control = new AC_PosControl(ahrs, inertial_nav, motors, *attitude_control);
    
    // Apply parameter-based control tuning
    attitude_control->load_parameters();
    pos_control->load_parameters();
    
    // Initialize navigation and mission systems
    mission.init();
    rally.init();
    fence.init();
    
    // Initialize communication systems with parameter-based configuration
    gcs().init();
    
    // Initialize notification system (LEDs, buzzer) with parameter configuration
    notify.init();
    
    // Setup parameter-based flight mode configuration
    init_flight_modes();
    
    // Set initial flight mode from parameters
    if (!set_mode((uint8_t)g.initial_mode.get(), ModeReason::INITIALISED)) {
        // Fallback to safe mode if initial mode invalid
        set_mode(0, ModeReason::INITIALISED);  // Mode 0 typically stabilize/manual
    }
    
    // Initialize logging system with parameter-based message selection
    logger.init(g.log_bitmask);
    
    // Complete vehicle-specific initialization
    init_ardupilot();
    
    hal.console->printf("Setup complete - vehicle ready\n");
}

/**
 * @brief Comprehensive parameter loading from all available sources
 * 
 * @details This method demonstrates the complete ArduPilot parameter loading
 *          sequence including EEPROM storage, default files, ROMFS parameters,
 *          and embedded defaults. The loading order is critical for proper
 *          parameter precedence and system behavior.
 * 
 * @section loading_precedence Parameter Loading Precedence
 * 
 * Parameters are loaded in this priority order:
 * 1. **EEPROM/Flash Storage**: User-configured values (highest priority)
 * 2. **Default Parameter Files**: Vehicle-specific defaults on SD card
 * 3. **ROMFS Parameters**: Embedded default files in firmware
 * 4. **Compiled Defaults**: Hard-coded default values in parameter tables
 * 
 * Source: Based on AP_Param::load_all() and vehicle-specific load procedures
 */
void ExampleVehicle::load_parameters(void) {
    
    hal.console->printf("Loading parameters...\n");
    
    // Initialize the parameter system with vehicle parameter table
    // This establishes the parameter namespace and storage structure
    if (!AP_Param::check_var_info()) {
        AP_HAL::panic("Bad parameter table - check parameter definitions");
    }
    
    // Load parameters from persistent storage (EEPROM/Flash)
    // This loads any previously saved user parameter modifications
    if (!load_parameters_from_eeprom()) {
        hal.console->printf("Warning: EEPROM parameter load failed\n");
    }
    
    // Load default parameter files from filesystem
    // These provide vehicle-specific baseline configurations
    load_default_parameter_file();
    
    // Load default parameters from ROMFS (embedded in firmware)
    // This provides fallback defaults when no SD card is present
    AP_Param::load_defaults_file("@ROMFS/defaults.parm", false);
    AP_Param::load_defaults_file("@ROMFS/defaults_copter.parm", false);
    
    // Load embedded parameter defaults compiled into firmware
    // This provides the ultimate fallback for critical parameters
    AP_Param::load_embedded_param_defaults(false);
    
    // Apply any vehicle-specific parameter defaults
    setup_parameter_defaults();
    
    // Validate parameter ranges and consistency
    validate_parameter_ranges();
    
    // Complete parameter system setup
    AP_Param::convert_old_parameters(nullptr, 0);
    AP_Param::setup_parameter_defaults();
    
    hal.console->printf("Parameters loaded successfully\n");
}

/**
 * @brief Load default parameters from filesystem  
 * 
 * @details This method demonstrates loading default parameter files from the
 *          SD card filesystem, following the standard ArduPilot search pattern
 *          for vehicle-specific and general default parameter files.
 * 
 * Source: Based on ArduPilot vehicle-specific default loading patterns
 */
void ExampleVehicle::load_default_parameter_file(void) {
    
    // Try to load vehicle-specific default parameter file first
    // This allows customization for specific vehicle configurations
    if (AP_Param::load_defaults_file("copter_defaults.parm", false)) {
        hal.console->printf("Loaded vehicle-specific defaults\n");
        return;
    }
    
    // Try standard default parameter file
    if (AP_Param::load_defaults_file("defaults.parm", false)) {
        hal.console->printf("Loaded standard defaults\n");
        return;
    }
    
    // No default file found - use compiled defaults only
    hal.console->printf("No default parameter file found - using compiled defaults\n");
}

/**
 * @brief Apply vehicle-specific parameter defaults
 * 
 * @details This method demonstrates how to apply vehicle-specific default
 *          parameter values that may differ from the compiled defaults based
 *          on vehicle configuration, hardware detection, or other factors.
 * 
 * Source: Based on ArduPilot vehicle-specific parameter customization patterns
 */
void ExampleVehicle::setup_parameter_defaults(void) {
    
    // Set vehicle-appropriate default logging bitmask if not configured
    if (!g.log_bitmask.configured()) {
        // Enable comprehensive logging for flight analysis
        g.log_bitmask.set_default(
            MASK_LOG_ATTITUDE_MED | MASK_LOG_GPS | MASK_LOG_PM |
            MASK_LOG_CTUN | MASK_LOG_NTUN | MASK_LOG_MODE |
            MASK_LOG_IMU | MASK_LOG_CMD | MASK_LOG_CURRENT |
            MASK_LOG_COMPASS | MASK_LOG_TECS | MASK_LOG_CAMERA |
            MASK_LOG_MOTBATT | MASK_LOG_RCIN | MASK_LOG_RCOUT |
            MASK_LOG_IMU_RAW
        );
    }
    
    // Set appropriate serial port defaults for vehicle telemetry
    if (!serial_manager.get_serial_baud(0)) {
        // USB console at 115200 baud by default
        serial_manager.set_console_baud(115200);
    }
    
    // Configure appropriate motor parameter defaults based on frame detection
    if (!g.motors.configured()) {
        // Set safe motor defaults for multirotor configuration
        g.motors.set_update_rate(400);  // 400Hz ESC update rate
        g.motors.set_interlock(true);   // Enable motor interlock safety
    }
    
    // Apply safety-appropriate failsafe defaults
    if (!g.failsafe_radio.configured()) {
        g.failsafe_radio.set_default(1);  // Enable radio failsafe by default
    }
    
    if (!g.failsafe_battery.configured()) {
        g.failsafe_battery.set_default(1);  // Enable battery failsafe by default
    }
}

// =============================================================================
// SECTION 5: PARAMETER VALIDATION AND PRE-ARM CHECKS
// =============================================================================

/**
 * @brief Comprehensive pre-arm parameter validation and safety checks
 * 
 * @details This method demonstrates the complete ArduPilot pre-arm check system
 *          that validates all critical parameters and system states before allowing
 *          vehicle arming. These checks prevent dangerous configurations and ensure
 *          safe vehicle operation.
 * 
 * @param display_failure Whether to display specific failure messages to user
 * 
 * @section check_categories Pre-arm Check Categories
 * 
 * The pre-arm system validates:
 * - **Parameter Consistency**: Related parameters have compatible values
 * - **Hardware Configuration**: All required sensors are functional
 * - **Safety Settings**: Failsafe systems are properly configured
 * - **Navigation Prerequisites**: GPS, compass, and EKF status validation
 * - **Control System Validation**: Motor mixing and control gain verification
 * 
 * Source: Based on ArduCopter::pre_arm_checks() and AP_Arming integration
 */
void ExampleVehicle::pre_arm_checks(bool display_failure) {
    
    bool pre_arm_ok = true;
    
    // Parameter consistency validation
    if (g.angle_max < 1000 || g.angle_max > 8000) {
        if (display_failure) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "PreArm: Angle Max out of range");
        }
        pre_arm_ok = false;
    }
    
    if (g.pilot_speed_up < 50 || g.pilot_speed_up > 500) {
        if (display_failure) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "PreArm: Pilot Speed Up out of range");  
        }
        pre_arm_ok = false;
    }
    
    // Flight mode parameter validation
    for (uint8_t i = 0; i < 6; i++) {
        uint8_t mode = 0;
        switch (i) {
            case 0: mode = g.flight_mode_1; break;
            case 1: mode = g.flight_mode_2; break;
            case 2: mode = g.flight_mode_3; break;
            case 3: mode = g.flight_mode_4; break;
            case 4: mode = g.flight_mode_5; break;
            case 5: mode = g.flight_mode_6; break;
        }
        
        if (!flight_mode_valid(mode)) {
            if (display_failure) {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "PreArm: Invalid flight mode %d on switch %d", 
                               (int)mode, i+1);
            }
            pre_arm_ok = false;
        }
    }
    
    // Failsafe configuration validation
    if (g.failsafe_radio == 0) {
        if (display_failure) {
            gcs().send_text(MAV_SEVERITY_WARNING, "PreArm: Radio failsafe disabled");
        }
    }
    
    if (g.failsafe_battery == 0) {
        if (display_failure) {
            gcs().send_text(MAV_SEVERITY_WARNING, "PreArm: Battery failsafe disabled");
        }
    }
    
    // Motor and control system parameter validation
    if (!motors.pre_arm_check(display_failure)) {
        pre_arm_ok = false;
    }
    
    if (!attitude_control->pre_arm_checks(display_failure)) {
        pre_arm_ok = false;
    }
    
    // Navigation system parameter validation
    if (g.gps_enabled && !gps.pre_arm_check(display_failure)) {
        pre_arm_ok = false;
    }
    
    if (!compass.pre_arm_check(display_failure)) {
        pre_arm_ok = false;
    }
    
    // Extended parameter validation from G2 parameters
    if (g2.guided_timeout < 0.1f || g2.guided_timeout > 30.0f) {
        if (display_failure) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "PreArm: Guided timeout out of range");
        }
        pre_arm_ok = false;
    }
    
    // Log pre-arm check results
    if (pre_arm_ok) {
        if (display_failure) {
            gcs().send_text(MAV_SEVERITY_INFO, "PreArm: All parameter checks passed");
        }
    } else {
        if (display_failure) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "PreArm: Parameter validation failed");
        }
    }
    
    // Update arming system with validation results
    AP::arming().set_pre_arm_check(AP_Arming::PreArmCheck::PARAMETERS, pre_arm_ok);
}

/**
 * @brief Validate parameter ranges and consistency across all subsystems
 * 
 * @details This method performs comprehensive parameter validation to ensure
 *          all parameter values are within acceptable ranges and that related
 *          parameters have consistent, compatible values.
 * 
 * Source: Based on ArduPilot parameter validation patterns
 */
void ExampleVehicle::validate_parameter_ranges(void) {
    
    // Flight control parameter range validation
    g.angle_max.set_range(1000, 8000);                    // 10-80 degrees maximum lean angle
    g.pilot_speed_up.set_range(50.0f, 500.0f);            // 0.5-5.0 m/s climb rate range
    g.pilot_speed_dn.set_range(50.0f, 500.0f);            // 0.5-5.0 m/s descent rate range
    g.pilot_accel_z.set_range(50.0f, 500.0f);             // 0.5-5.0 m/s² acceleration range
    g.land_speed.set_range(30.0f, 200.0f);                // 0.3-2.0 m/s landing speed range
    
    // Flight mode parameter validation
    g.flight_mode_1.set_range(0, 255);                    // Valid flight mode range
    g.flight_mode_2.set_range(0, 255);
    g.flight_mode_3.set_range(0, 255);
    g.flight_mode_4.set_range(0, 255);
    g.flight_mode_5.set_range(0, 255);
    g.flight_mode_6.set_range(0, 255);
    g.flight_mode_chan.set_range(1, 16);                  // Valid RC channel range
    
    // Failsafe parameter validation
    g.failsafe_radio.set_range(0, 2);                     // 0=disabled, 1=enabled, 2=enabled_no_fs
    g.failsafe_battery.set_range(0, 2);                   // 0=disabled, 1=land, 2=RTL
    g.failsafe_gcs.set_range(0, 2);                       // 0=disabled, 1=enabled, 2=smart_RTL
    g.failsafe_ekf_thresh.set_range(0.5f, 2.0f);          // EKF error threshold range
    
    // Extended parameter validation (G2 parameters)
    g2.wp_navalt_min.set_range(0.0f, 200.0f);             // 0-200m minimum navigation altitude
    g2.guided_timeout.set_range(0.1f, 30.0f);             // 0.1-30s guided mode timeout
    g2.fs_gcs_timeout.set_range(1.0f, 30.0f);             // 1-30s GCS failsafe timeout
    g2.takeoff_throttle_slew_time.set_range(0.5f, 10.0f); // 0.5-10s throttle slew time
    
    hal.console->printf("Parameter ranges validated\n");
}

// =============================================================================
// SECTION 6: PARAMETER RESET AND FACTORY DEFAULT PROCEDURES
// =============================================================================

/**
 * @brief Reset all parameters to factory default values
 * 
 * @details This method demonstrates the complete ArduPilot parameter reset
 *          procedure that restores all parameters to their compiled default
 *          values. This is used for factory reset operations and recovery
 *          from corrupted parameter configurations.
 * 
 * @warning This operation cannot be undone and will erase all user parameter
 *          customizations. Should only be used when explicitly requested by user.
 * 
 * Source: Based on ArduPilot parameter reset procedures
 */
void ExampleVehicle::reset_parameters_to_defaults(void) {
    
    hal.console->printf("Resetting all parameters to factory defaults...\n");
    
    // Erase all stored parameters from EEPROM/Flash
    AP_Param::erase_all();
    
    // Force reload of all default values from parameter tables
    AP_Param::load_all();
    
    // Reapply vehicle-specific defaults
    setup_parameter_defaults();
    
    // Save the default parameters to persistent storage
    AP_Param::save_all();
    
    // Notify ground control stations of parameter reset
    gcs().send_text(MAV_SEVERITY_WARNING, "Parameters reset to factory defaults");
    
    // Log the parameter reset event
    logger.Write_Event(DATA_FACTORY_RESET);
    
    hal.console->printf("Factory reset complete - reboot recommended\n");
}

/**
 * @brief Reset only control tuning parameters to defaults
 * 
 * @details This method demonstrates selective parameter reset that restores
 *          only flight control tuning parameters while preserving other
 *          configuration settings. This is useful for resetting poor tuning
 *          without losing other customizations.
 * 
 * Source: Based on ArduPilot selective parameter reset patterns
 */
void ExampleVehicle::reset_control_tuning(void) {
    
    hal.console->printf("Resetting control tuning parameters...\n");
    
    // Reset attitude control parameters to defaults
    attitude_control->reset_rate_controller_gains();
    attitude_control->reset_angle_controller_gains();
    
    // Reset position control parameters to defaults  
    pos_control->reset_gains();
    
    // Reset motor parameters to safe defaults
    motors.reset_to_defaults();
    
    // Reset flight performance parameters
    g.angle_max.set_and_save(3000);                       // 30 degree max lean
    g.pilot_speed_up.set_and_save(250.0f);                // 2.5 m/s climb rate
    g.pilot_speed_dn.set_and_save(150.0f);                // 1.5 m/s descent rate
    g.pilot_accel_z.set_and_save(250.0f);                 // 2.5 m/s² acceleration
    g.land_speed.set_and_save(50.0f);                     // 0.5 m/s landing speed
    
    // Save tuning parameters to persistent storage
    AP_Param::save_all();
    
    // Notify ground control stations
    gcs().send_text(MAV_SEVERITY_INFO, "Control tuning reset to defaults");
    
    // Log the tuning reset event
    logger.Write_Event(DATA_TUNING_RESET);
    
    hal.console->printf("Control tuning reset complete\n");
}

// =============================================================================
// SECTION 7: PARAMETER SYNCHRONIZATION WITH GROUND CONTROL STATIONS
// =============================================================================

/**
 * @brief Handle parameter synchronization with ground control stations
 * 
 * @details This method demonstrates how ArduPilot synchronizes parameter
 *          changes with ground control stations using the MAVLink parameter
 *          protocol. This includes parameter upload, download, and real-time
 *          change notification.
 * 
 * Source: Based on GCS_MAVLink parameter handling integration
 */
void ExampleVehicle::handle_parameter_sync(void) {
    
    // Parameter change notification - called when parameters are modified
    // This ensures ground control stations are updated with parameter changes
    static uint32_t last_param_count = 0;
    uint32_t current_param_count = AP_Param::count_parameters();
    
    if (current_param_count != last_param_count) {
        // Parameter count changed - notify all connected GCS instances
        gcs().send_parameter_count_all();
        last_param_count = current_param_count;
    }
    
    // Handle pending parameter download requests from ground control stations
    // This processes MAVLink parameter request messages
    gcs().update_send();
    
    // Process any queued parameter save operations
    // This ensures modified parameters are written to persistent storage
    AP_Param::flush();
}

/**
 * @brief Vehicle-specific parameter metadata for ground control station integration
 * 
 * @details This method demonstrates how to provide enhanced parameter metadata
 *          to ground control stations including parameter descriptions, units,
 *          ranges, and increment values for better user interface presentation.
 * 
 * Source: Based on ArduPilot parameter metadata patterns
 */
void ExampleVehicle::setup_parameter_metadata(void) {
    
    // Enhanced parameter metadata for improved ground control station display
    // This metadata is transmitted to ground control stations for better user experience
    
    // Flight mode parameter metadata
    g.flight_mode_1.set_metadata("Flight mode on 6-position switch position 1", "Mode", 0, 255, 1);
    g.flight_mode_2.set_metadata("Flight mode on 6-position switch position 2", "Mode", 0, 255, 1);
    g.flight_mode_3.set_metadata("Flight mode on 6-position switch position 3", "Mode", 0, 255, 1);
    g.flight_mode_4.set_metadata("Flight mode on 6-position switch position 4", "Mode", 0, 255, 1);
    g.flight_mode_5.set_metadata("Flight mode on 6-position switch position 5", "Mode", 0, 255, 1);
    g.flight_mode_6.set_metadata("Flight mode on 6-position switch position 6", "Mode", 0, 255, 1);
    
    // Performance parameter metadata
    g.pilot_speed_up.set_metadata("Maximum pilot climb rate", "cm/s", 50.0f, 500.0f, 10.0f);
    g.pilot_speed_dn.set_metadata("Maximum pilot descent rate", "cm/s", 50.0f, 500.0f, 10.0f);
    g.pilot_accel_z.set_metadata("Maximum vertical acceleration", "cm/s²", 50.0f, 500.0f, 10.0f);
    g.land_speed.set_metadata("Automatic landing descent rate", "cm/s", 30.0f, 200.0f, 5.0f);
    g.angle_max.set_metadata("Maximum lean angle", "cdeg", 1000, 8000, 100);
    
    // Safety parameter metadata  
    g.failsafe_radio.set_metadata("Radio failsafe behavior", "", 0, 2, 1);
    g.failsafe_battery.set_metadata("Battery failsafe behavior", "", 0, 2, 1);
    g.failsafe_gcs.set_metadata("Ground station failsafe behavior", "", 0, 2, 1);
    g.failsafe_ekf_thresh.set_metadata("EKF failsafe error threshold", "", 0.5f, 2.0f, 0.1f);
}

// =============================================================================
// SECTION 8: LEGACY PARAMETER PATTERN DOCUMENTATION
// =============================================================================

/**
 * @section legacy_patterns Legacy Parameter Integration Patterns
 * 
 * @details Earlier versions of ArduPilot (pre-v4.0) used different macro patterns
 *          for parameter integration. While these are no longer used in current
 *          code, understanding them is helpful for analyzing older implementations
 *          and understanding the evolution of the parameter system.
 * 
 * @subsection legacy_macros Legacy Parameter Macros (Historical Reference)
 * 
 * **GSCALAR(variable, name, default) - Legacy Scalar Parameter Macro**
 * 
 * The GSCALAR macro was used for simple scalar parameters in older ArduPilot versions:
 * 
 * ```cpp
 * // Legacy pattern (pre-v4.0):
 * GSCALAR(throttle_min, "THR_MIN", 0),
 * GSCALAR(throttle_max, "THR_MAX", 1000), 
 * GSCALAR(angle_max, "ANGLE_MAX", 4500),
 * 
 * // Modern equivalent (v4.0+):
 * AP_GROUPINFO("THR_MIN", 0, Parameters, throttle_min, 0),
 * AP_GROUPINFO("THR_MAX", 1, Parameters, throttle_max, 1000),
 * AP_GROUPINFO("ANGLE_MAX", 2, Parameters, angle_max, 4500),
 * ```
 * 
 * **GGROUP(object, name, class) - Legacy Group Parameter Macro**
 * 
 * The GGROUP macro was used for parameter objects with their own parameter tables:
 * 
 * ```cpp
 * // Legacy pattern (pre-v4.0):
 * GGROUP(motors, "MOT_", AP_Motors),
 * GGROUP(attitude_control, "ATC_", AC_AttitudeControl),
 * GGROUP(pos_control, "PSC_", AC_PosControl),
 * 
 * // Modern equivalent (v4.0+):
 * AP_SUBGROUPINFO(motors, "MOT_", 10, Parameters, AP_Motors),
 * AP_SUBGROUPINFO(attitude_control, "ATC_", 11, Parameters, AC_AttitudeControl),
 * AP_SUBGROUPINFO(pos_control, "PSC_", 12, Parameters, AC_PosControl),
 * ```
 * 
 * **GOBJECT(object, name, class) - Legacy Object Parameter Macro**
 * 
 * The GOBJECT macro was similar to GGROUP but for objects without parameter prefixes:
 * 
 * ```cpp
 * // Legacy pattern (pre-v4.0):
 * GOBJECT(compass, "COMPASS_", Compass),
 * GOBJECT(gps, "GPS_", AP_GPS),
 * GOBJECT(barometer, "BARO_", AP_Baro),
 * 
 * // Modern equivalent (v4.0+):
 * AP_SUBGROUPINFO(compass, "COMPASS_", 20, Parameters, AP_Compass),
 * AP_SUBGROUPINFO(gps, "GPS_", 21, Parameters, AP_GPS),
 * AP_SUBGROUPINFO(barometer, "BARO_", 22, Parameters, AP_Baro),
 * ```
 * 
 * @subsection migration_guide Legacy to Modern Migration Guide
 * 
 * When updating older ArduPilot code or understanding legacy implementations:
 * 
 * 1. **Replace GSCALAR**: Use AP_GROUPINFO with explicit parameter index
 * 2. **Replace GGROUP/GOBJECT**: Use AP_SUBGROUPINFO with proper offset calculation  
 * 3. **Add Parameter Indices**: Modern macros require explicit index assignment
 * 4. **Update Table Structure**: Use AP_GROUPEND terminator instead of legacy terminators
 * 5. **Maintain Parameter Keys**: Ensure k_param_* enumeration values remain unchanged
 * 
 * @warning When migrating legacy parameter code, never change parameter keys or 
 *          indices as this will break EEPROM parameter storage compatibility.
 * 
 * @note Legacy patterns are provided for reference only - all new code should
 *       use the modern AP_GROUPINFO_* macro patterns demonstrated above.
 */

// =============================================================================
// SECTION 9: ADVANCED PARAMETER INTEGRATION EXAMPLES
// =============================================================================

/**
 * @brief Example of advanced parameter table extension with dynamic features
 * 
 * @details This example demonstrates advanced parameter system features including
 *          dynamic parameter registration, conditional compilation integration,
 *          and runtime parameter table modification for scripting and plugin systems.
 * 
 * Source: Based on AP_Scripting and advanced ArduPilot parameter patterns
 */ 
class ExampleAdvancedParameters {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Conditional parameter compilation based on feature availability
#if AP_SCRIPTING_ENABLED
    AP_Int8  scripting_enable;              ///< Enable Lua scripting system
    AP_Int32 scripting_heap_size;           ///< Lua heap size in bytes
    AP_Float scripting_timeout;             ///< Script execution timeout
#endif

#if HAL_WITH_ESC_TELEM
    AP_Int8  esc_telem_enable;              ///< Enable ESC telemetry collection
    AP_Int16 esc_telem_rate;                ///< ESC telemetry update rate  
#endif

#if AP_RANGEFINDER_ENABLED
    AP_Float rangefinder_gain;              ///< Rangefinder measurement gain
    AP_Int8  rangefinder_enable;            ///< Enable rangefinder integration
#endif

    // Frame-type specific parameters with visibility flags
    AP_Int8  multi_motor_count;             ///< Number of motors (multirotor only)
    AP_Float heli_cyclic_max;               ///< Maximum cyclic angle (helicopter only)  
    AP_Float plane_airspeed_cruise;         ///< Cruise airspeed (fixed-wing only)

    // Dynamic parameter registration example
    void register_dynamic_parameters(void);
    void unregister_dynamic_parameters(void);
};

const AP_Param::GroupInfo ExampleAdvancedParameters::var_info[] = {
    
    // Conditionally compiled parameters based on feature availability
#if AP_SCRIPTING_ENABLED
    AP_GROUPINFO_FLAGS("SCR_ENABLE", 1, ExampleAdvancedParameters, scripting_enable, 0, AP_PARAM_FLAG_ENABLE),
    AP_GROUPINFO("SCR_HEAP_SIZE", 2, ExampleAdvancedParameters, scripting_heap_size, 32768),
    AP_GROUPINFO("SCR_TIMEOUT", 3, ExampleAdvancedParameters, scripting_timeout, 3.0f),
#endif

#if HAL_WITH_ESC_TELEM
    AP_GROUPINFO("ESC_TLM_ENABLE", 10, ExampleAdvancedParameters, esc_telem_enable, 1),
    AP_GROUPINFO("ESC_TLM_RATE", 11, ExampleAdvancedParameters, esc_telem_rate, 10),
#endif

#if AP_RANGEFINDER_ENABLED 
    AP_GROUPINFO("RNGFND_GAIN", 20, ExampleAdvancedParameters, rangefinder_gain, 1.0f),
    AP_GROUPINFO("RNGFND_ENABLE", 21, ExampleAdvancedParameters, rangefinder_enable, 0),
#endif

    // Frame-type specific parameters with visibility control
    AP_GROUPINFO_FRAME("MOTOR_COUNT", 30, ExampleAdvancedParameters, multi_motor_count, 4, 
                       AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_TRICOPTER),
    AP_GROUPINFO_FRAME("H_CYC_MAX", 31, ExampleAdvancedParameters, heli_cyclic_max, 4500.0f,
                       AP_PARAM_FRAME_HELI),
    AP_GROUPINFO_FRAME("AIRSPEED_CRUISE", 32, ExampleAdvancedParameters, plane_airspeed_cruise, 12.0f,
                       AP_PARAM_FRAME_PLANE),

    AP_GROUPEND
};

/**
 * @brief Example implementation of complete vehicle parameter system
 * 
 * @details This final example brings together all the parameter integration
 *          concepts into a complete, working vehicle parameter system that
 *          demonstrates real-world ArduPilot parameter integration patterns.
 */
void example_complete_parameter_integration(void) {
    
    hal.console->printf("ArduPilot Vehicle Parameter Integration Example\n");
    hal.console->printf("=============================================\n\n");
    
    // Step 1: Parameter system initialization
    hal.console->printf("1. Initializing parameter system...\n");
    
    ExampleVehicle vehicle;
    
    // Step 2: Load parameters from all sources
    hal.console->printf("2. Loading parameters from storage and defaults...\n");
    vehicle.load_parameters();
    
    // Step 3: Validate parameter configuration
    hal.console->printf("3. Validating parameter ranges and consistency...\n");
    vehicle.parameter_check_all();
    
    // Step 4: Initialize subsystems with parameter-based configuration
    hal.console->printf("4. Initializing subsystems with parameter configuration...\n");
    vehicle.init_ardupilot();
    
    // Step 5: Demonstrate parameter access patterns
    hal.console->printf("5. Demonstrating parameter access patterns...\n");
    
    // Reading parameter values
    float max_climb_rate = vehicle.g.pilot_speed_up.get();
    uint8_t initial_mode = vehicle.g.initial_mode.get();
    bool radio_failsafe_enabled = (vehicle.g.failsafe_radio.get() != 0);
    
    hal.console->printf("   Max climb rate: %.1f cm/s\n", max_climb_rate);
    hal.console->printf("   Initial mode: %d\n", (int)initial_mode);
    hal.console->printf("   Radio failsafe: %s\n", radio_failsafe_enabled ? "enabled" : "disabled");
    
    // Modifying parameter values
    vehicle.g.pilot_speed_up.set_and_save(300.0f);
    vehicle.g2.guided_timeout.set_and_save(5.0f);
    
    // Step 6: Demonstrate pre-arm parameter validation
    hal.console->printf("6. Running pre-arm parameter validation...\n");
    vehicle.pre_arm_checks(true);
    
    // Step 7: Demonstrate parameter reset functionality
    hal.console->printf("7. Parameter reset capabilities available...\n");
    // vehicle.reset_parameters_to_defaults();  // Commented out to prevent actual reset
    
    hal.console->printf("\nParameter integration example complete!\n");
    hal.console->printf("All major ArduPilot parameter patterns demonstrated.\n");
}

// Global parameter instance following ArduPilot singleton pattern
ExampleVehicle vehicle;

// =============================================================================
// DOCUMENTATION FOOTER
// =============================================================================

/**
 * @section conclusion Vehicle Parameter Integration Conclusion
 * 
 * This comprehensive example demonstrates all key aspects of ArduPilot vehicle
 * parameter integration including:
 * 
 * - **Parameter Table Definition**: Using modern AP_GROUPINFO_* macros for organized parameter tables
 * - **Vehicle Integration**: Proper integration with AP_Vehicle base class and parameter system
 * - **Initialization Sequences**: Complete parameter loading and system setup procedures
 * - **Default Management**: Loading defaults from files, ROMFS, and embedded sources
 * - **Validation Systems**: Comprehensive pre-arm checks and parameter consistency validation
 * - **GCS Integration**: Parameter synchronization with ground control stations via MAVLink
 * - **Reset Procedures**: Factory reset and selective parameter reset functionality
 * - **Advanced Features**: Conditional compilation, frame-specific parameters, and dynamic registration
 * 
 * @section implementation_guidelines Implementation Guidelines
 * 
 * When implementing vehicle parameter integration:
 * 
 * 1. **Follow Established Patterns**: Use the parameter table structures demonstrated here
 * 2. **Maintain Compatibility**: Never change parameter keys or indices once released
 * 3. **Validate Thoroughly**: Implement comprehensive pre-arm parameter validation
 * 4. **Document Parameters**: Provide descriptions, ranges, and units for all parameters
 * 5. **Test Systematically**: Verify parameter loading, saving, and reset functionality
 * 6. **Plan for Growth**: Use G2 extension pattern when approaching parameter table limits
 * 
 * @section reference_implementation Reference Implementation
 * 
 * This example is based on actual ArduPilot implementations:
 * - **ArduCopter**: Multi-rotor helicopter parameter integration (ArduCopter/Parameters.*)
 * - **ArduPlane**: Fixed-wing aircraft parameter integration (ArduPlane/Parameters.*)
 * - **Rover**: Ground vehicle parameter integration (Rover/Parameters.*)
 * - **AP_Vehicle**: Common vehicle parameter integration (libraries/AP_Vehicle/)
 * - **AP_Param**: Core parameter system implementation (libraries/AP_Param/)
 * 
 * @warning This file is for documentation and examples only. Do not attempt to
 *          compile this file directly - it is intended as a comprehensive reference
 *          for implementing parameter integration in actual ArduPilot vehicle code.
 * 
 * @author ArduPilot Development Team
 * @version 4.5+ (demonstrates current best practices)
 * @date 2024 (current implementation patterns)
 * 
 * @see libraries/AP_Param/AP_Param.h for core parameter system documentation
 * @see ArduCopter/Parameters.h for real-world multirotor parameter implementation
 * @see ArduPlane/Parameters.h for real-world fixed-wing parameter implementation
 * @see libraries/AP_Vehicle/AP_Vehicle.h for vehicle base class integration
 */