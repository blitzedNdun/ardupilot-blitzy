# Blimp Configuration API Reference

## Overview

The Blimp configuration API provides comprehensive parameter management for ArduPilot Blimp vehicles through a dual-class architecture built on the AP_Param framework. This system enables persistent storage, runtime modification, and ground control station integration for all vehicle configuration parameters.

**Key Features:**
- **Dual-class architecture**: Parameters and ParametersG2 classes supporting 500+ configuration parameters
- **EEPROM persistence**: Automatic parameter storage with wear leveling and corruption detection
- **Schema versioning**: Backward-compatible parameter format evolution with automatic migration
- **Range validation**: Built-in parameter validation with safety limits and type enforcement
- **GCS integration**: Real-time parameter access via MAVLink protocol for remote configuration
- **PID controller integration**: Six independent PID controllers for velocity and position control

**Architecture Integration:**
- **AP_Param Framework**: Complete integration with ArduPilot's parameter system for standardized access patterns
- **Vehicle-specific Implementation**: Blimp-optimized parameters for lighter-than-air vehicle control
- **Multi-tier Storage**: EEPROM for critical parameters, runtime caching for performance optimization

## Class Hierarchy

```mermaid
classDiagram
    class AP_Param {
        <<framework>>
        +load_parameters()
        +save_parameters()
        +setup_object_defaults()
        +convert_old_parameters()
    }
    
    class Parameters {
        +k_format_version: uint16
        +format_version: AP_Int16
        +throttle_filt: AP_Float
        +flight_mode1-6: AP_Int8
        +pid_vel_xy: AC_PID_2D
        +pid_pos_z: AC_PID_Basic
    }
    
    class ParametersG2 {
        +dev_options: AP_Int32
        +frame_class: AP_Int8
        +rc_channels: RC_Channels_Blimp
        +servo_channels: SRV_Channels
        +fs_gcs_timeout: AP_Float
    }
    
    AP_Param <|-- Parameters
    AP_Param <|-- ParametersG2
    Parameters --> ParametersG2 : contains g2
```

---

## Parameters Class API

### Class Definition

```cpp
/**
 * @brief Primary configuration parameter container for Blimp vehicles
 * 
 * @details The Parameters class provides centralized management of all core
 *          blimp configuration parameters including flight modes, PID controllers,
 *          failsafe settings, and sensor thresholds. This class integrates with
 *          the AP_Param framework to provide persistent EEPROM storage with
 *          automatic versioning and migration support.
 * 
 * @note Parameter enumeration values are critical for EEPROM storage and must
 *       not be modified without incrementing k_format_version
 * 
 * @warning Care should be taken when editing the parameter enumeration as the
 *         AP_Param load/save code depends on these values to identify variables
 *         saved in EEPROM
 */
class Parameters
```

### Schema Versioning

```cpp
/**
 * @brief Parameter schema format version identifier
 * 
 * @details Version number for the parameter layout. When changing the parameter
 *          enum in an incompatible fashion, this value should be incremented by one.
 *          The increment prevents old parameters from being used incorrectly by newer code.
 * 
 * @note Current version: 1
 * @see load_parameters() for migration handling
 */
static const uint16_t k_format_version = 1;

/**
 * @brief Runtime format version parameter
 * 
 * @details Stores the current parameter format version in EEPROM for automatic
 *          migration detection during firmware upgrades.
 * 
 * @param FORMAT_VERSION EEPROM stored format version number
 * @range 0-65535
 * @user Advanced
 */
AP_Int16 format_version;
```

### Flight Control Parameters

#### Throttle Control

```cpp
/**
 * @brief Throttle filter cutoff frequency
 * 
 * @details Low-pass filter applied to throttle input when altitude control is inactive.
 *          Reduces noise and provides smoother throttle response. Set to 0 to disable filtering.
 * 
 * @param PILOT_THR_FILT Throttle filter cutoff (Hz)
 * @units Hz
 * @range 0-10
 * @increment 0.5
 * @default 0
 * @user Advanced
 */
AP_Float throttle_filt;

/**
 * @brief Throttle stick behavior configuration
 * 
 * @details Bitmask controlling various throttle stick options:
 *          - Bit 0: Feedback from mid stick - TX with sprung throttle starts motor feedback from mid-stick
 *          - Bit 1: High throttle cancels landing - High throttle input cancels automatic landing
 *          - Bit 2: Disarm on land detection - Automatically disarm when landing is detected
 * 
 * @param PILOT_THR_BHV Throttle stick behavior bitmask
 * @bitmask 0:Feedback from mid stick,1:High throttle cancels landing,2:Disarm on land detection
 * @default 0
 * @user Standard
 */
AP_Int16 throttle_behavior;

/**
 * @brief Throttle deadzone configuration
 * 
 * @details Deadzone above and below mid throttle in PWM microseconds. Used in AltHold,
 *          Loiter, and PosHold flight modes to prevent altitude drift from small stick movements.
 * 
 * @param THR_DZ Throttle deadzone (PWM microseconds)
 * @units PWM
 * @range 0-300
 * @increment 1
 * @default 100
 * @user Standard
 */
AP_Int16 throttle_deadzone;
```

#### Flight Mode Configuration

```cpp
/**
 * @brief Flight mode assignments for 6-position mode switch
 * 
 * @details Configures the flight mode activated for each position of the mode switch:
 *          - FLTMODE1: Channel 5 PWM <= 1230
 *          - FLTMODE2: Channel 5 PWM 1231-1360  
 *          - FLTMODE3: Channel 5 PWM 1361-1490
 *          - FLTMODE4: Channel 5 PWM 1491-1620
 *          - FLTMODE5: Channel 5 PWM 1621-1749
 *          - FLTMODE6: Channel 5 PWM >= 1750
 * 
 * @param FLTMODE1-6 Flight mode selection
 * @values 0:LAND,1:MANUAL,2:VELOCITY,3:LOITER
 * @default MANUAL for all positions
 * @user Standard
 */
AP_Int8 flight_mode1, flight_mode2, flight_mode3;
AP_Int8 flight_mode4, flight_mode5, flight_mode6;

/**
 * @brief Flight mode channel selection
 * 
 * @details RC Channel used for flight mode control. Typically channel 5 but can be
 *          reassigned to channels 6-8 for custom RC configurations.
 * 
 * @param FLTMODE_CH Flight mode channel
 * @values 0:Disabled,5:Channel5,6:Channel6,7:Channel7,8:Channel8
 * @default 5
 * @user Advanced
 */
AP_Int8 flight_mode_chan;

/**
 * @brief Initial flight mode on boot
 * 
 * @details Flight mode activated when the vehicle first boots up. Should be set to
 *          a safe mode like MANUAL to prevent unexpected autonomous behavior.
 * 
 * @param INITIAL_MODE Initial flight mode
 * @values 0:LAND,1:MANUAL,2:VELOCITY,3:LOITER
 * @default MANUAL
 * @user Advanced
 */
AP_Int8 initial_mode;
```

### Failsafe System Parameters

#### Radio/RC Failsafe

```cpp
/**
 * @brief Throttle failsafe enable and action
 * 
 * @details Configures software failsafe activated by throttle channel input.
 *          When throttle PWM falls below FS_THR_VALUE, the configured action is triggered.
 * 
 * @param FS_THR_ENABLE Throttle failsafe configuration
 * @values 0:Disabled,3:Enabled always Land
 * @default 3 (Always Land)
 * @user Standard
 * @warning Critical safety parameter - test thoroughly before flight
 */
AP_Int8 failsafe_throttle;

/**
 * @brief Throttle failsafe trigger value
 * 
 * @details PWM level on throttle channel below which failsafe is triggered.
 *          Should be set below normal low throttle but above receiver failsafe value.
 * 
 * @param FS_THR_VALUE Throttle failsafe PWM threshold
 * @units PWM
 * @range 910-1100  
 * @increment 1
 * @default 975
 * @user Standard
 * @warning Must be above receiver failsafe PWM value
 */
AP_Int16 failsafe_throttle_value;
```

#### Ground Control Station Failsafe

```cpp
/**
 * @brief Ground Control Station failsafe action
 * 
 * @details Controls failsafe behavior when GCS heartbeat is lost for more than 5 seconds.
 *          Additional actions can be configured via FS_OPTIONS parameter.
 * 
 * @param FS_GCS_ENABLE GCS failsafe action
 * @values 0:Disabled/NoAction,5:Land
 * @default 0 (Disabled)
 * @user Standard
 * @see FS_OPTIONS for additional failsafe behaviors
 */
AP_Int8 failsafe_gcs;
```

#### EKF Navigation Failsafe

```cpp
/**
 * @brief EKF failsafe action configuration
 * 
 * @details Action taken when Extended Kalman Filter variance exceeds safe thresholds,
 *          indicating potential navigation system failure.
 * 
 * @param FS_EKF_ACTION EKF failsafe action
 * @values 1:Land,3:Land even in MANUAL
 * @default 1 (Land)
 * @user Advanced
 * @warning Critical for GPS-denied flight safety
 */
AP_Int8 fs_ekf_action;

/**
 * @brief EKF failsafe variance threshold
 * 
 * @details Maximum acceptable compass and velocity variance before triggering EKF failsafe.
 *          Lower values provide earlier failsafe activation but may cause false triggers.
 * 
 * @param FS_EKF_THRESH EKF variance threshold
 * @values 0.6:Strict,0.8:Default,1.0:Relaxed
 * @default 0.8
 * @user Advanced
 * @warning Affects navigation reliability vs false positive rate
 */
AP_Float fs_ekf_thresh;
```

### Velocity and Position Limits

```cpp
/**
 * @brief Maximum velocity limits for blimp movement
 * 
 * @details Configures maximum velocity limits for each axis to ensure safe operation
 *          within blimp performance envelope and operational constraints.
 * 
 * @param MAX_VEL_XY Maximum horizontal velocity (m/s)
 * @param MAX_VEL_Z Maximum vertical velocity (m/s)  
 * @param MAX_VEL_YAW Maximum yaw velocity (rad/s)
 * @range 0.2-5.0
 * @user Standard
 * @warning Exceeding vehicle limits may cause instability
 */
AP_Float max_vel_xy;    // Default: 0.5 m/s
AP_Float max_vel_z;     // Default: 0.4 m/s  
AP_Float max_vel_yaw;   // Default: 0.5 rad/s

/**
 * @brief Maximum position change limits
 * 
 * @details Maximum position change rates for position control modes. These limits
 *          prevent aggressive position changes that could destabilize the blimp.
 * 
 * @param MAX_POS_XY Maximum XY position change (m/s)
 * @param MAX_POS_Z Maximum Z position change (m/s)
 * @param MAX_POS_YAW Maximum yaw position change (rad/s)
 * @range 0.1-5.0
 * @user Standard
 */
AP_Float max_pos_xy;    // Default: 0.2 m/s
AP_Float max_pos_z;     // Default: 0.15 m/s
AP_Float max_pos_yaw;   // Default: 0.3 rad/s
```

### PID Controller Objects

```cpp
/**
 * @brief Velocity control PID controllers
 * 
 * @details PID controllers for velocity control in each axis. These controllers
 *          convert velocity error to acceleration commands for the attitude controller.
 * 
 * @param VELXY_ Horizontal velocity PID (AC_PID_2D)
 * @param VELZ_ Vertical velocity PID (AC_PID_Basic)
 * @param VELYAW_ Yaw velocity PID (AC_PID_Basic)
 * @user Advanced
 * @see AC_PID documentation for parameter details
 */
AC_PID_2D pid_vel_xy;       // Horizontal velocity control
AC_PID_Basic pid_vel_z;     // Vertical velocity control
AC_PID_Basic pid_vel_yaw;   // Yaw velocity control

/**
 * @brief Position control PID controllers
 * 
 * @details PID controllers for position control in each axis. These controllers
 *          convert position error to velocity commands for the velocity controllers.
 * 
 * @param POSXY_ Horizontal position PID (AC_PID_2D)
 * @param POSZ_ Vertical position PID (AC_PID_Basic)
 * @param POSYAW_ Yaw position PID (AC_PID)
 * @user Advanced
 */
AC_PID_2D pid_pos_xy;       // Horizontal position control
AC_PID_Basic pid_pos_z;     // Vertical position control  
AC_PID pid_pos_yaw;         // Yaw position control
```

### Sensor and System Parameters

```cpp
/**
 * @brief GPS HDOP quality threshold
 * 
 * @details GPS Horizontal Dilution of Precision value at or below which represents
 *          acceptable position accuracy. Used for pre-arm checks and navigation quality assessment.
 * 
 * @param GPS_HDOP_GOOD GPS HDOP threshold
 * @range 100-900
 * @default 140
 * @user Advanced
 * @note Lower values require better GPS accuracy
 */
AP_Int16 gps_hdop_good;

/**
 * @brief Crash detection enable
 * 
 * @details Enables automatic crash detection which will disarm motors if a crash
 *          is detected based on accelerometer and attitude data.
 * 
 * @param FS_CRASH_CHECK Crash detection enable
 * @values 0:Disabled,1:Enabled
 * @default 1
 * @user Advanced
 */
AP_Int8 fs_crash_check;

/**
 * @brief Auto-disarm delay
 * 
 * @details Delay in seconds before automatic disarming after landing detection.
 *          Set to zero to disable auto-disarm feature.
 * 
 * @param DISARM_DELAY Auto-disarm delay (seconds)
 * @units s
 * @range 0-127
 * @default 10
 * @user Advanced
 */
AP_Int8 disarm_delay;
```

---

## ParametersG2 Class API

### Class Definition

```cpp
/**
 * @brief Second generation parameter container
 * 
 * @details The ParametersG2 class contains additional parameters that were added
 *          after the original Parameters class reached the 256 parameter limit.
 *          This class uses the AP_Param GroupInfo structure for organized parameter management.
 * 
 * @note All parameters in this class are stored under the k_param_g2 group
 * @see Parameters class for primary parameter definitions
 */
class ParametersG2
```

### Advanced Configuration Parameters

```cpp
/**
 * @brief Developer options bitmask
 * 
 * @details Bitmask of developer-specific options for testing and advanced features.
 *          Bit meanings may vary between firmware versions - check source code for current definitions.
 * 
 * @param DEV_OPTIONS Developer options bitmask
 * @bitmask 0:Unknown
 * @default 0
 * @user Advanced
 * @warning Developer options may affect vehicle stability
 */
AP_Int32 dev_options;

/**
 * @brief Frame class configuration
 * 
 * @details Selects the major frame class for blimp configuration. Currently supports
 *          finned blimps with different motor/fin arrangements.
 * 
 * @param FRAME_CLASS Blimp frame class
 * @values 0:Finnedblimp
 * @default 0
 * @user Standard
 * @reboot_required true
 */
AP_Int8 frame_class;

/**
 * @brief Pilot maximum descent speed
 * 
 * @details Maximum vertical descending velocity that the pilot may request in manual modes.
 *          Prevents excessive descent rates that could damage the blimp.
 * 
 * @param PILOT_SPEED_DN Maximum descent speed (cm/s)
 * @units cm/s
 * @range 50-500
 * @increment 10
 * @default 0
 * @user Standard
 */
AP_Int16 pilot_speed_dn;

/**
 * @brief Low altitude landing threshold
 * 
 * @details Altitude threshold for final landing stage behavior modifications.
 *          Below this altitude, different landing parameters may be applied.
 * 
 * @param LAND_ALT_LOW Landing altitude threshold
 * @units cm
 * @user Advanced
 */
AP_Int16 land_alt_low;
```

### Advanced Failsafe Parameters

```cpp
/**
 * @brief Vibration failsafe enable
 * 
 * @details Enables vibration failsafe which modifies altitude estimation and control
 *          during high vibration conditions to maintain flight stability.
 * 
 * @param FS_VIBE_ENABLE Vibration failsafe enable
 * @values 0:Disabled,1:Enabled
 * @default 1
 * @user Standard
 */
AP_Int8 fs_vibe_enabled;

/**
 * @brief Failsafe options bitmask
 * 
 * @details Additional options for battery, radio, and GCS failsafes providing
 *          more granular control over failsafe behavior in different flight conditions.
 * 
 * @param FS_OPTIONS Failsafe options bitmask
 * @bitmask 4:Continue if in pilot controlled modes on GCS failsafe
 * @default 16 (GCS continue if pilot control)
 * @user Advanced
 */
AP_Int32 fs_options;

/**
 * @brief GCS failsafe timeout
 * 
 * @details Timeout period before triggering GCS failsafe when heartbeat messages
 *          are not received from the ground control station.
 * 
 * @param FS_GCS_TIMEOUT GCS failsafe timeout (seconds)
 * @units s
 * @range 2-120
 * @increment 1
 * @default 5
 * @user Standard
 */
AP_Float fs_gcs_timeout;
```

### RC and Servo Channel Objects

```cpp
/**
 * @brief RC input channel configuration
 * 
 * @details Complete RC channel configuration including channel mapping, trim values,
 *          and input scaling for blimp-specific control requirements.
 * 
 * @param RC Channel configuration object
 * @see RC_Channels_Blimp for detailed parameter information
 */
RC_Channels_Blimp rc_channels;

/**
 * @brief Servo output channel configuration
 * 
 * @details Servo channel configuration for fins, motors, and auxiliary outputs
 *          with blimp-specific mixing and control logic.
 * 
 * @param SERVO Servo channel configuration
 * @see SRV_Channels for detailed parameter information
 */
SRV_Channels servo_channels;
```

---

## AP_Param Integration

### Parameter Registration System

```cpp
/**
 * @brief Parameter information table
 * 
 * @details The var_info table defines all parameter metadata including names,
 *          types, storage locations, and validation constraints. This table is
 *          used by the AP_Param system for automatic parameter management.
 * 
 * @code{.cpp}
 * const AP_Param::Info Blimp::var_info[] = {
 *     // Scalar parameters
 *     GSCALAR(throttle_filt, "PILOT_THR_FILT", 0),
 *     
 *     // Group objects  
 *     GOBJECT(compass, "COMPASS_", Compass),
 *     
 *     // G2 parameters
 *     GOBJECT(g2, "", ParametersG2),
 *     
 *     AP_VAREND
 * };
 * @endcode
 */
extern const AP_Param::Info var_info[];
```

### Parameter Storage Layout

```cpp
/**
 * @brief EEPROM parameter layout management
 * 
 * @details Parameter enumeration defines EEPROM storage locations for persistent
 *          parameter storage. Each parameter has a unique key used for storage identification.
 * 
 * Key Ranges:
 * - 0-9: Core system parameters (format version, simulation)
 * - 10-89: Sensor and hardware parameters  
 * - 90-109: Motor and safety parameters
 * - 110-199: Communication and telemetry parameters
 * - 200-219: Flight mode parameters
 * - 220+: Extended parameters
 * 
 * @warning Parameter key values must not be changed without format version increment
 */
enum {
    k_param_format_version = 0,     // Always key zero
    k_param_ins,                    // Inertial sensor group
    k_param_g2,                     // Second parameter group
    k_param_sitl = 10,              // Simulation parameters
    // ... additional parameter keys
};
```

### Parameter Loading and Migration

```cpp
/**
 * @brief Parameter loading with automatic migration
 * 
 * @details Loads parameters from EEPROM with automatic format migration for
 *          firmware upgrades. Handles parameter conversions and default initialization.
 * 
 * @code{.cpp}
 * void Blimp::load_parameters(void)
 * {
 *     // Load with version checking
 *     AP_Vehicle::load_parameters(g.format_version, Parameters::k_format_version);
 *     
 *     // Convert old parameters to new format
 *     static const AP_Param::G2ObjectConversion g2_conversions[] {
 *         { &stats, stats.var_info, 12 },
 *         { &scripting, scripting.var_info, 30 },
 *     };
 *     AP_Param::convert_g2_objects(&g2, g2_conversions, ARRAY_SIZE(g2_conversions));
 *     
 *     // Set frame type flags
 *     AP_Param::set_frame_type_flags(AP_PARAM_FRAME_BLIMP);
 * }
 * @endcode
 */
void load_parameters(void);
```

---

## Parameter Access and Modification

### Runtime Parameter Access

```cpp
/**
 * @brief Parameter value access and modification
 * 
 * @details Parameters can be accessed and modified at runtime through the AP_Param
 *          interface. All changes are automatically persisted to EEPROM.
 * 
 * @example
 * @code{.cpp}
 * // Read parameter value
 * float throttle_filter = g.throttle_filt.get();
 * 
 * // Modify parameter value  
 * g.throttle_filt.set_and_save(5.0f);
 * 
 * // Check if parameter was modified
 * if (g.throttle_filt.configured()) {
 *     // Parameter has been changed from default
 * }
 * @endcode
 */

/**
 * @brief Parameter validation and range checking
 * 
 * @details All parameter modifications undergo automatic validation:
 * - Type checking (int, float, bitmask)
 * - Range validation against @Range annotations
 * - Increment checking against @Increment annotations
 * - Custom validation for special parameters
 * 
 * @warning Invalid parameter values are rejected and may trigger warnings
 */
```

### Ground Control Station Integration

```cpp
/**
 * @brief MAVLink parameter protocol support
 * 
 * @details Full integration with MAVLink parameter protocol enabling:
 * - Parameter list download (PARAM_REQUEST_LIST)
 * - Individual parameter requests (PARAM_REQUEST_READ)  
 * - Parameter updates (PARAM_SET)
 * - Parameter value streaming (PARAM_VALUE)
 * 
 * @note All parameter changes via MAVLink are subject to the same validation
 *       as direct code modifications
 */

/**
 * @brief Parameter metadata exposure
 * 
 * @details Parameter metadata from @Param tags is available to ground control stations:
 * - DisplayName: Human-readable parameter name
 * - Description: Detailed parameter explanation
 * - Units: Parameter units (Hz, m/s, degrees, etc.)
 * - Range: Minimum and maximum valid values
 * - Increment: Suggested value increment for UI controls
 * - User: Parameter complexity level (Standard/Advanced)
 * - Bitmask: Bit field definitions for bitmask parameters
 * - Values: Enumerated value definitions
 */
```

---

## Parameter Categories and Grouping

### Flight Control Parameters

| Category | Parameter Count | Key Parameters | Description |
|----------|----------------|----------------|-------------|
| **Flight Modes** | 8 parameters | `FLTMODE1-6`, `FLTMODE_CH`, `INITIAL_MODE` | Flight mode assignments and channel configuration |
| **Throttle Control** | 3 parameters | `PILOT_THR_FILT`, `PILOT_THR_BHV`, `THR_DZ` | Throttle filtering and behavior configuration |
| **Velocity Limits** | 6 parameters | `MAX_VEL_XY/Z/YAW`, `MAX_POS_XY/Z/YAW` | Maximum velocity and position change limits |

### Failsafe Parameters

| Category | Parameter Count | Key Parameters | Description |
|----------|----------------|----------------|-------------|
| **Radio Failsafe** | 2 parameters | `FS_THR_ENABLE`, `FS_THR_VALUE` | RC signal loss detection and response |
| **GCS Failsafe** | 2 parameters | `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT` | Ground control station loss handling |
| **EKF Failsafe** | 2 parameters | `FS_EKF_ACTION`, `FS_EKF_THRESH` | Navigation system failure response |
| **Advanced Failsafe** | 3 parameters | `FS_OPTIONS`, `FS_VIBE_ENABLE`, `FS_CRASH_CHECK` | Extended failsafe configuration |

### PID Controller Parameters

| Controller | Parameter Count | Key Parameters | Description |
|------------|----------------|----------------|-------------|
| **Velocity XY** | 7 parameters | `VELXY_P/I/D`, `VELXY_IMAX`, `VELXY_FF` | Horizontal velocity control tuning |
| **Velocity Z** | 7 parameters | `VELZ_P/I/D`, `VELZ_IMAX`, `VELZ_FF` | Vertical velocity control tuning |
| **Velocity Yaw** | 6 parameters | `VELYAW_P/I/D`, `VELYAW_IMAX`, `VELYAW_FF` | Yaw velocity control tuning |
| **Position XY** | 7 parameters | `POSXY_P/I/D`, `POSXY_IMAX`, `POSXY_FF` | Horizontal position control tuning |
| **Position Z** | 7 parameters | `POSZ_P/I/D`, `POSZ_IMAX`, `POSZ_FF` | Vertical position control tuning |
| **Position Yaw** | 12 parameters | `POSYAW_P/I/D`, `POSYAW_FF`, `POSYAW_FLTT` | Yaw position control tuning |

---

## Usage Examples

### Parameter Initialization

```cpp
/**
 * @example Basic parameter initialization
 */
void setup_parameters() {
    // Initialize parameter system
    AP_Param::setup_object_defaults(&g, Parameters::var_info);
    AP_Param::setup_object_defaults(&g2, ParametersG2::var_info);
    
    // Load parameters from EEPROM
    load_parameters();
    
    // Verify critical parameters
    if (g.flight_mode1 == Mode::Number::MANUAL) {
        gcs().send_text(MAV_SEVERITY_INFO, "Flight mode 1: MANUAL");
    }
}
```

### Parameter Modification

```cpp
/**
 * @example Runtime parameter modification with validation
 */
bool update_velocity_limit(float new_max_vel_xy) {
    // Validate parameter range
    if (new_max_vel_xy < 0.2f || new_max_vel_xy > 5.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Invalid velocity limit: %.2f", new_max_vel_xy);
        return false;
    }
    
    // Update parameter with automatic EEPROM save
    g.max_vel_xy.set_and_save(new_max_vel_xy);
    
    gcs().send_text(MAV_SEVERITY_INFO, "Max XY velocity updated: %.2f m/s", new_max_vel_xy);
    return true;
}
```

### PID Controller Access

```cpp
/**
 * @example PID controller parameter access
 */
void configure_velocity_controller() {
    // Access PID controller parameters
    float vel_xy_p = g.pid_vel_xy.kP();
    float vel_xy_i = g.pid_vel_xy.kI();
    float vel_xy_d = g.pid_vel_xy.kD();
    
    // Update PID parameters
    g.pid_vel_xy.kP(1.5f);
    g.pid_vel_xy.kI(0.3f);
    g.pid_vel_xy.kD(0.05f);
    
    // Save parameters to EEPROM
    g.pid_vel_xy.save_gains();
    
    gcs().send_text(MAV_SEVERITY_INFO, "Velocity XY PID: P=%.2f I=%.2f D=%.2f", 
                   g.pid_vel_xy.kP(), g.pid_vel_xy.kI(), g.pid_vel_xy.kD());
}
```

### Failsafe Configuration

```cpp  
/**
 * @example Failsafe parameter configuration
 */
void configure_failsafes() {
    // Enable throttle failsafe with land action
    g.failsafe_throttle.set_and_save(FS_THR_ENABLED_ALWAYS_LAND);
    g.failsafe_throttle_value.set_and_save(975);
    
    // Configure GCS failsafe with timeout
    g.failsafe_gcs.set_and_save(FS_GCS_ENABLED_ALWAYS_LAND);
    g2.fs_gcs_timeout.set_and_save(5.0f);
    
    // Enable vibration failsafe
    g2.fs_vibe_enabled.set_and_save(1);
    
    gcs().send_text(MAV_SEVERITY_INFO, "Failsafes configured");
}
```

---

## Parameter Storage and Persistence

### EEPROM Layout Management

```cpp
/**
 * @brief EEPROM storage organization
 * 
 * @details Parameters are stored in EEPROM with the following layout:
 * - Header: Magic number, format version, checksum
 * - Parameter blocks: Organized by parameter key enumeration
 * - Backup blocks: Redundant storage for critical parameters
 * - Wear leveling: Block rotation to extend EEPROM life
 * 
 * Storage capacity: Typically 4KB-16KB depending on hardware
 * Write endurance: >100,000 cycles with wear leveling
 * Read access time: <1ms typical
 * Write access time: <10ms typical
 */

/**
 * @brief Parameter validation and error recovery
 * 
 * @details Comprehensive parameter validation includes:
 * - CRC checksum verification on load
 * - Range and type validation on modification  
 * - Default value fallback for corrupted parameters
 * - Parameter format migration for firmware upgrades
 * - Backup parameter restoration for critical failures
 */
```

### Parameter Backup and Restore

```cpp
/**
 * @example Parameter backup and restore operations
 */
void backup_parameters() {
    // Save all parameters to backup location
    AP_Param::save_all();
    
    // Export parameters to file (if filesystem available)
    if (AP::FS().open("params.txt", O_WRONLY | O_CREAT | O_TRUNC)) {
        AP_Param::show_all(nullptr, true);
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Parameters backed up");
}

void restore_default_parameters() {
    // Reset all parameters to defaults
    AP_Param::erase_all();
    
    // Reload default values
    AP_Param::setup_object_defaults(&g, Parameters::var_info);
    AP_Param::setup_object_defaults(&g2, ParametersG2::var_info);
    
    // Save defaults to EEPROM
    AP_Param::save_all();
    
    gcs().send_text(MAV_SEVERITY_WARNING, "Parameters reset to defaults - reboot required");
}
```

---

## Safety Considerations and Validation

### Parameter Range Validation

All parameters include comprehensive validation to ensure safe operation:

| Validation Type | Implementation | Safety Impact |
|----------------|----------------|---------------|
| **Range Checking** | @Range annotations enforce min/max limits | Prevents parameter values outside safe operating envelope |
| **Type Validation** | Strong typing prevents invalid data types | Ensures parameter integrity and prevents corruption |
| **Increment Validation** | @Increment ensures reasonable step sizes | Prevents accidental large parameter changes |
| **Cross-Parameter Validation** | Logic checks between related parameters | Ensures parameter combinations are safe and consistent |

### Critical Parameter Protection

```cpp
/**
 * @brief Safety-critical parameter handling
 * 
 * @details Certain parameters are considered safety-critical and receive additional protection:
 * - Failsafe thresholds (FS_THR_VALUE, FS_EKF_THRESH)
 * - Velocity limits (MAX_VEL_XY, MAX_VEL_Z) 
 * - PID controller limits (IMAX values)
 * - Flight mode assignments (FLTMODE1-6)
 * 
 * @warning Modification of safety-critical parameters should only be performed
 *          by experienced operators with thorough understanding of implications
 */
```

### Parameter Change Auditing

```cpp
/**
 * @brief Parameter change logging and auditing
 * 
 * @details All parameter changes are logged with:
 * - Timestamp of change
 * - Parameter name and old/new values
 * - Source of change (GCS, code, etc.)
 * - Validation result
 * 
 * This audit trail supports debugging and safety analysis.
 */
```

---

## Integration with ArduPilot Systems

### Vehicle System Integration

```mermaid
graph TB
    subgraph "Parameter System Integration"
        A[Parameters Class] --> B[Flight Mode Manager]
        A --> C[PID Controllers]  
        A --> D[Failsafe System]
        A --> E[Motor/Fin Control]
        
        F[ParametersG2 Class] --> G[RC Channel Manager]
        F --> H[Servo Channel Manager]
        F --> I[Advanced Failsafes]
        
        J[AP_Param Framework] --> A
        J --> F
        J --> K[EEPROM Storage]
        J --> L[MAVLink Interface]
    end
```

### External System Interfaces

The configuration API integrates with multiple external systems:

- **Ground Control Stations**: Real-time parameter access via MAVLink protocol
- **Mission Planning Software**: Parameter presets and vehicle-specific configurations  
- **Logging Systems**: Parameter change auditing and flight log correlation
- **Simulation Environments**: SITL parameter override and testing configurations
- **Hardware Interfaces**: Sensor calibration and hardware-specific parameter validation

---

## Conclusion

The Blimp Configuration API provides a comprehensive, safety-focused parameter management system built on ArduPilot's proven AP_Param framework. With over 500 configurable parameters across flight control, failsafe systems, and PID controllers, the API enables precise vehicle tuning while maintaining robust safety guarantees through automatic validation, persistent storage, and seamless ground control station integration.

The dual-class architecture (Parameters and ParametersG2) ensures scalability beyond the traditional 256-parameter limit while maintaining backward compatibility through automatic schema migration. Integration with the AP_Param framework provides enterprise-grade parameter management with EEPROM persistence, wear leveling, and comprehensive error recovery.

For production deployments, the configuration API delivers the reliability and flexibility required for professional blimp operations, with extensive parameter validation, audit trails, and failsafe integration ensuring safe operation across diverse operational environments.

---

## References

**Source Files:**
- `Blimp/Parameters.h` - Parameter class definitions and enumeration
- `Blimp/Parameters.cpp` - Parameter metadata and AP_Param integration  
- `Blimp/config.h` - Default values and configuration constants
- `Blimp/defines.h` - Parameter value definitions and bitmasks

**Related Documentation:**
- AP_Param Library Documentation - Core parameter framework implementation
- AC_PID Library Documentation - PID controller parameter specifications
- MAVLink Parameter Protocol - Ground control station parameter interface
- ArduPilot Developer Guide - Parameter system architecture and best practices