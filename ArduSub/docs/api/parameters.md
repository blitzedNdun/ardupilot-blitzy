# ArduSub Parameter System API Documentation

## Overview

The ArduSub parameter system provides comprehensive configuration management for underwater vehicle operations, featuring persistent storage, validation, and submarine-specific safety constraints. The system implements a dual-class architecture with Parameters (primary configuration) and ParametersG2 (extended parameters) to support advanced features while maintaining EEPROM compatibility.

#### Architecture Diagram

```mermaid
classDiagram
    Parameters <|-- Sub : uses
    ParametersG2 <|-- Sub : uses
    Parameters --> AP_Param : inherits
    ParametersG2 --> AP_Param : inherits
    
    class Parameters {
        +static k_format_version : uint16
        +format_version : AP_Int16
        +throttle_filt : AP_Float
        +failsafe_leak : AP_Int8
        +surface_depth : AP_Float
        +pilot_speed_up : AP_Int16
        +frame_configuration : AP_Int8
        +jbtn_0..31 : JSButton[32]
    }
    
    class ParametersG2 {
        +proximity : AP_Proximity
        +rc_channels : RC_Channels_Sub
        +servo_channels : SRV_Channels
        +backup_origin_lat : AP_Float
        +surface_nobaro_thrust : AP_Float
        +actuators : Actuators
    }
```

## Primary Parameters Class

### Class Definition

**Source:** `ArduSub/Parameters.h:11-385`, `ArduSub/Parameters.cpp:25-742`

```cpp
/**
 * @brief Global parameter class for ArduSub configuration management
 * 
 * @details The Parameters class provides comprehensive configuration storage
 *          for all submarine operational parameters including failsafe settings,
 *          vehicle dynamics, pilot input limits, and joystick button mappings.
 *          Parameters are stored in EEPROM with checksums and version control.
 * 
 * @note This class manages over 200 individual parameters with compile-time
 *       key assignment and runtime validation
 * @warning Modifying parameter enumeration requires k_format_version increment
 *          to prevent incompatibility with existing configurations
 */
class Parameters {
public:
    static const uint16_t k_format_version = 1;  ///< EEPROM format version
    
    // Core parameter storage members
    AP_Int16 format_version;                     ///< Version tracking for migration
    AP_Float throttle_filt;                      ///< Throttle filter cutoff frequency
    // ... (additional members documented below)
};
```

### Format Version Management

#### k_format_version

```cpp
/**
 * @brief Parameter layout version identifier
 * 
 * @details Version number used to ensure parameter compatibility across
 *          firmware upgrades. Incremented when incompatible parameter
 *          layout changes are made to prevent data corruption.
 * 
 * @note Current version: 1
 * @warning Never decrement this value - only increment for layout changes
 * @see load_parameters() for migration handling
 */
static const uint16_t k_format_version = 1;
```

**Version History:**
- Version 1: Initial ArduSub parameter layout with submarine-specific parameters

**Migration Policy:**
- Automatic parameter conversion during firmware upgrade
- Default value substitution for missing parameters
- Backup parameter block validation and recovery

## Surface and Depth Control Parameters

### Surface Depth Configuration

#### SURFACE_DEPTH

```cpp
/**
 * @param SURFACE_DEPTH
 * @brief Depth reading at surface reference level
 * 
 * @details The depth the external pressure sensor will read when the vehicle
 *          is considered at the surface. Used for depth calculations and
 *          surface mode operation. Negative values indicate sensor reads
 *          above atmospheric pressure at surface.
 * 
 * @units cm (centimeters)
 * @range -100 to 0 cm
 * @default SURFACE_DEPTH_DEFAULT
 * @user Standard
 * 
 * @note Critical for accurate depth measurement and surface mode operation
 * @warning Incorrect calibration can cause surface mode navigation errors
 * @see surface_max_throttle for surface throttle limiting
 */
AP_Float surface_depth;
```

#### SURFACE_MAX_THR

```cpp
/**
 * @param SURFACE_MAX_THR
 * @brief Maximum throttle limitation at surface
 * 
 * @details Maximum throttle value when vehicle is at surface. Throttle is
 *          linearly scaled from full power to this limit as vehicle approaches
 *          surface (starting 1 meter from surface). Only upward throttle is
 *          limited to prevent surface breaching.
 * 
 * @units Ratio (0.0 = no throttle, 1.0 = full throttle)
 * @range 0.0 to 1.0
 * @default 0.1f (10% maximum throttle at surface)
 * @increment 0.01
 * @user Standard
 * 
 * @note Prevents aggressive surface breaching while maintaining control
 * @warning Setting too low may prevent emergency ascent capability
 * @see surface_depth for surface detection threshold
 */
AP_Float surface_max_throttle;
```

### Rangefinder Surface Tracking

#### SURFTRAK_DEPTH

```cpp
/**
 * @param SURFTRAK_DEPTH
 * @brief Minimum depth for surface tracking mode engagement
 * 
 * @details SURFTRAK mode will attempt to keep the submarine below this depth
 *          using rangefinder for surface distance measurement. Mode provides
 *          automatic surface following for shallow water operations.
 * 
 * @units cm (centimeters below surface)
 * @default SURFTRAK_DEPTH_DEFAULT
 * @user Standard
 * 
 * @note Requires functional rangefinder for operation
 * @warning Failure to maintain minimum depth may cause surface collision
 * @see RNGFND_SQ_MIN for rangefinder signal quality requirements
 */
AP_Float surftrak_depth;
```

## Failsafe System Parameters

The ArduSub failsafe system implements multiple independent safety mechanisms to ensure safe operation during system failures or communication loss.

### Ground Control Station Failsafe

#### FS_GCS_ENABLE

```cpp
/**
 * @param FS_GCS_ENABLE
 * @brief Ground Control Station heartbeat failsafe action
 * 
 * @details Controls automatic response when GCS heartbeat messages are not
 *          received within the timeout period. Essential for autonomous
 *          operation safety when surface communication is lost.
 * 
 * @values 0:Disabled, 1:Warn only, 2:Disarm, 3:Enter depth hold mode, 4:Enter surface mode
 * @default FS_GCS_DISARM (2)
 * @user Standard
 * 
 * @note Surface mode (4) provides emergency ascent for communication recovery
 * @warning Disabling GCS failsafe removes critical safety protection
 * @see FS_GCS_TIMEOUT for trigger delay configuration
 */
AP_Int8 failsafe_gcs;
```

#### FS_GCS_TIMEOUT

```cpp
/**
 * @param FS_GCS_TIMEOUT
 * @brief GCS communication timeout threshold
 * 
 * @details Time delay before GCS failsafe activation after last received
 *          heartbeat message. Allows for temporary communication interruptions
 *          without triggering emergency procedures.
 * 
 * @units s (seconds)
 * @default FS_GCS_TIMEOUT_S
 * @increment 1
 * @user Standard
 * @range 1 to 300 seconds
 * 
 * @note Shorter timeouts provide faster response but may cause false triggers
 * @warning Timeout must account for normal communication latency variations
 */
AP_Float failsafe_gcs_timeout;
```

### Leak Detection Failsafe

#### FS_LEAK_ENABLE

```cpp
/**
 * @param FS_LEAK_ENABLE
 * @brief Water leak detection failsafe response
 * 
 * @details Configures automatic response when water ingress is detected by
 *          leak sensors. Critical safety feature for pressure hull integrity
 *          monitoring and emergency surface procedures.
 * 
 * @values 0:Disabled, 1:Warn only, 2:Enter surface mode
 * @default FS_LEAK_WARN_ONLY (1)
 * @user Standard
 * 
 * @note Surface mode provides immediate emergency ascent capability
 * @warning Disabling leak failsafe removes critical flooding protection
 * @see LEAK detector configuration for sensor setup
 */
AP_Int8 failsafe_leak;
```

### Internal Pressure and Temperature Monitoring

#### FS_PRESS_ENABLE

```cpp
/**
 * @param FS_PRESS_ENABLE
 * @brief Internal pressure monitoring failsafe
 * 
 * @details Monitors internal pressure hull integrity and triggers warnings
 *          when pressure exceeds safe operating limits. Prevents catastrophic
 *          pressure hull failure through early detection.
 * 
 * @values 0:Disabled, 1:Warn only
 * @default FS_PRESS_DISABLED (0)
 * @user Standard
 * 
 * @note Currently supports warning only - no automatic actions
 * @warning High internal pressure indicates potential seal failure
 * @see FS_PRESS_MAX for pressure threshold configuration
 */
AP_Int8 failsafe_pressure;
```

#### FS_PRESS_MAX

```cpp
/**
 * @param FS_PRESS_MAX
 * @brief Maximum internal pressure threshold
 * 
 * @details Maximum allowable internal pressure before failsafe activation.
 *          Threshold should be set based on pressure hull specifications
 *          and safety margins for equipment protection.
 * 
 * @units Pa (Pascals)
 * @default FS_PRESS_MAX_DEFAULT
 * @user Standard
 * 
 * @note Monitor pressure trends for predictive maintenance
 * @warning Exceeding pressure limits may indicate imminent hull failure
 */
AP_Int32 failsafe_pressure_max;
```

#### FS_TEMP_ENABLE / FS_TEMP_MAX

```cpp
/**
 * @param FS_TEMP_ENABLE
 * @brief Internal temperature monitoring failsafe
 * 
 * @details Monitors internal temperature for equipment protection and
 *          thermal management. High temperatures may indicate cooling
 *          system failure or excessive component loading.
 * 
 * @values 0:Disabled, 1:Warn only
 * @default FS_TEMP_DISABLED (0)
 * @user Standard
 * 
 * @param FS_TEMP_MAX
 * @brief Maximum internal temperature threshold
 * @units degC (degrees Celsius)
 * @default FS_TEMP_MAX_DEFAULT
 * 
 * @note Temperature monitoring protects sensitive electronics
 * @warning High temperatures may cause permanent component damage
 */
AP_Int8 failsafe_temperature;
AP_Int8 failsafe_temperature_max;
```

### Pilot Input Failsafe

#### FS_PILOT_INPUT

```cpp
/**
 * @param FS_PILOT_INPUT
 * @brief Pilot input activity monitoring
 * 
 * @details Monitors for continued pilot input activity and triggers failsafe
 *          when no input is received within timeout period. Provides safety
 *          for unattended operation or pilot incapacitation scenarios.
 * 
 * @values 0:Disabled, 1:Warn Only, 2:Disarm
 * @default FS_PILOT_INPUT_DISARM (2)
 * @user Standard
 * 
 * @note Disarm action ensures vehicle safety during pilot absence
 * @warning May interfere with programmed autonomous missions
 * @see FS_PILOT_TIMEOUT for activation delay
 */
AP_Int8 failsafe_pilot_input;
```

#### FS_PILOT_TIMEOUT

```cpp
/**
 * @param FS_PILOT_TIMEOUT
 * @brief Pilot input timeout period
 * 
 * @details Maximum time allowed between pilot inputs before failsafe
 *          activation. Balances safety requirements with operational
 *          flexibility for brief pilot attention lapses.
 * 
 * @units s (seconds)
 * @range 0.1 to 3.0 seconds
 * @default 3.0f
 * @user Standard
 * 
 * @note Shorter timeouts provide faster safety response
 * @warning Very short timeouts may cause inadvertent activation
 */
AP_Float failsafe_pilot_input_timeout;
```

### EKF and Navigation Failsafes

#### FS_EKF_ACTION

```cpp
/**
 * @param FS_EKF_ACTION
 * @brief Extended Kalman Filter failsafe response
 * 
 * @details Configures response when EKF navigation solution becomes
 *          unreliable or divergent. Critical for maintaining navigation
 *          accuracy and preventing position estimation errors.
 * 
 * @values 0:Disabled, 1:Warn only, 2:Disarm
 * @default FS_EKF_ACTION_DEFAULT
 * @user Advanced
 * 
 * @note EKF failures indicate navigation system degradation
 * @warning Navigation errors can cause mission failures or collisions
 * @see FS_EKF_THRESH for sensitivity adjustment
 */
AP_Int8 fs_ekf_action;
```

#### FS_EKF_THRESH

```cpp
/**
 * @param FS_EKF_THRESH
 * @brief EKF variance threshold for failsafe trigger
 * 
 * @details Maximum acceptable compass and velocity variance before EKF
 *          failsafe activation. Higher values provide more tolerance for
 *          temporary navigation degradation.
 * 
 * @values 0.6:Strict, 0.8:Default, 1.0:Relaxed
 * @default FS_EKF_THRESHOLD_DEFAULT
 * @user Advanced
 * 
 * @note Strict settings provide early fault detection
 * @warning Relaxed settings may allow dangerous navigation errors
 */
AP_Float fs_ekf_thresh;
```

#### FS_TERRAIN_ENAB

```cpp
/**
 * @param FS_TERRAIN_ENAB
 * @brief Terrain following failsafe action
 * 
 * @details Controls response when terrain information is lost during AUTO
 *          mode operation. Prevents terrain collision during autonomous
 *          navigation when terrain database becomes unavailable.
 * 
 * @values 0:Disarm, 1:Hold Position, 2:Surface
 * @default FS_TERRAIN_DISARM (0)
 * @user Standard
 * 
 * @note Surface mode provides safe emergency ascent
 * @warning Terrain loss during bottom-following can cause ground collision
 */
AP_Int8 failsafe_terrain;
```

## Vehicle Control Parameters

### Pilot Speed and Acceleration Limits

#### PILOT_SPEED_UP

```cpp
/**
 * @param PILOT_SPEED_UP
 * @brief Maximum pilot-commanded vertical ascending velocity
 * 
 * @details Limits the maximum vertical ascending speed that can be commanded
 *          by pilot input. Prevents excessive ascent rates that could cause
 *          rapid decompression, surface breaching, or loss of control.
 * 
 * @units cm/s (centimeters per second)
 * @range 20 to 500 cm/s
 * @increment 10
 * @default PILOT_VELZ_MAX
 * @user Standard
 * 
 * @note Conservative limits improve vehicle stability and safety
 * @warning High ascent rates may cause uncontrolled surface breaching
 * @see PILOT_SPEED_DN for descending velocity limits
 */
AP_Int16 pilot_speed_up;
```

#### PILOT_SPEED_DN

```cpp
/**
 * @param PILOT_SPEED_DN
 * @brief Maximum pilot-commanded vertical descending velocity
 * 
 * @details Limits maximum vertical descending speed for pilot safety and
 *          bottom collision avoidance. Zero value disables limit and allows
 *          unrestricted descent rates.
 * 
 * @units cm/s (centimeters per second)
 * @range 20 to 500 cm/s (0 = unlimited)
 * @increment 10
 * @default 0 (unlimited descent)
 * @user Standard
 * 
 * @note Zero default allows emergency descent capability
 * @warning Unlimited descent may cause bottom collision without care
 * @see PILOT_SPEED_UP for ascending velocity limits
 */
AP_Int16 pilot_speed_dn;
```

#### PILOT_SPEED

```cpp
/**
 * @param PILOT_SPEED
 * @brief Maximum pilot-commanded horizontal velocity
 * 
 * @details Limits horizontal movement speed in all pilot-controlled modes.
 *          Provides speed limiting for safety, precision maneuvering, and
 *          equipment protection in confined spaces.
 * 
 * @units cm/s (centimeters per second)
 * @range 10 to 500 cm/s
 * @increment 10
 * @default PILOT_SPEED_DEFAULT
 * @user Standard
 * 
 * @note Lower speeds improve precision control in tight spaces
 * @warning High speeds may overwhelm pilot reaction time
 */
AP_Int16 pilot_speed;
```

#### PILOT_ACCEL_Z

```cpp
/**
 * @param PILOT_ACCEL_Z
 * @brief Vertical acceleration limit for pilot control
 * 
 * @details Maximum vertical acceleration used when pilot controls altitude.
 *          Higher values provide more responsive control but may cause
 *          abrupt movements and reduce vehicle stability.
 * 
 * @units cm/s/s (centimeters per second squared)
 * @range 50 to 500 cm/s/s
 * @increment 10
 * @default PILOT_ACCEL_Z_DEFAULT
 * @user Standard
 * 
 * @note Moderate acceleration provides good response with stability
 * @warning High acceleration may cause pilot disorientation
 */
AP_Int16 pilot_accel_z;
```

### Vehicle Frame Configuration

#### FRAME_CONFIG

```cpp
/**
 * @param FRAME_CONFIG
 * @brief Vehicle frame and motor configuration type
 * 
 * @details Defines the physical configuration of thrusters and vehicle frame
 *          for proper motor mixing and control allocation. Must match actual
 *          hardware configuration for safe operation.
 * 
 * @values 0:BlueROV1, 1:Vectored, 2:Vectored_6DOF, 3:Vectored_6DOF_90, 
 *         4:SimpleROV-3, 5:SimpleROV-4, 6:SimpleROV-5, 7:Custom
 * @default AP_Motors6DOF::SUB_FRAME_VECTORED (1)
 * @user Standard
 * @reboot_required true
 * 
 * @note Incorrect configuration can cause unstable or inverted control
 * @warning Requires reboot to take effect - verify configuration before use
 * @see Motor configuration documentation for frame-specific details
 */
AP_Int8 frame_configuration;
```

### Throttle Control Parameters

#### PILOT_THR_FILT

```cpp
/**
 * @param PILOT_THR_FILT
 * @brief Throttle input filter cutoff frequency
 * 
 * @details Low-pass filter applied to throttle input when altitude control
 *          is inactive. Reduces noise and provides smoother throttle response.
 *          Zero value disables filtering.
 * 
 * @units Hz (Hertz)
 * @range 0 to 10 Hz
 * @increment 0.5
 * @default 0 (disabled)
 * @user Advanced
 * 
 * @note Filtering improves throttle smoothness but may reduce responsiveness
 * @warning Heavy filtering may mask important pilot input changes
 */
AP_Float throttle_filt;
```

#### THR_DZ

```cpp
/**
 * @param THR_DZ
 * @brief Throttle stick deadzone
 * 
 * @details PWM deadzone above and below mid-throttle position. Used in
 *          AltHold, Loiter, and PosHold flight modes to define neutral
 *          throttle position and prevent drift from stick centering errors.
 * 
 * @units PWM (microseconds)
 * @range 0 to 300 PWM
 * @increment 1
 * @default THR_DZ_DEFAULT
 * @user Standard
 * 
 * @note Larger deadzone reduces sensitivity but may feel less responsive
 * @warning Too small deadzone may cause altitude drift from stick noise
 */
AP_Int16 throttle_deadzone;
```

## Joystick and Button Configuration

### Joystick Gain System

#### JS_GAIN_DEFAULT

```cpp
/**
 * @param JS_GAIN_DEFAULT
 * @brief Default joystick gain at system startup
 * 
 * @details Initial gain multiplier applied to all joystick inputs at boot.
 *          Must be within the range defined by JS_GAIN_MIN and JS_GAIN_MAX.
 *          Current gain accessible via NAMED_VALUE_FLOAT MAVLink message 'PilotGain'.
 * 
 * @range 0.1 to 1.0
 * @default 0.5
 * @user Standard
 * 
 * @note Moderate default provides good balance of control authority and precision
 * @warning Gain affects all pilot inputs - verify safe operation at all settings
 * @see JS_GAIN_MIN, JS_GAIN_MAX for operational range
 */
AP_Float gain_default;
```

#### JS_GAIN_MAX / JS_GAIN_MIN

```cpp
/**
 * @param JS_GAIN_MAX
 * @brief Maximum allowable joystick gain
 * 
 * @details Upper limit for joystick gain adjustment during operation.
 *          Prevents excessive gain settings that could cause loss of control
 *          or damage from over-aggressive inputs.
 * 
 * @range 0.2 to 1.0
 * @default 1.0
 * @user Standard
 * 
 * @param JS_GAIN_MIN  
 * @brief Minimum allowable joystick gain
 * 
 * @details Lower limit for joystick gain adjustment. Ensures minimum
 *          control authority is always available for emergency maneuvering.
 * 
 * @range 0.1 to 0.8
 * @default 0.25
 * @user Standard
 * 
 * @note Range allows for both precision and emergency control modes
 * @warning Ensure minimum gain provides adequate emergency control authority
 */
AP_Float maxGain;
AP_Float minGain;
```

#### JS_GAIN_STEPS

```cpp
/**
 * @param JS_GAIN_STEPS
 * @brief Number of discrete gain adjustment steps
 * 
 * @details Controls number of steps between minimum and maximum joystick gain
 *          when adjusted using button commands. Set to 1 to always use
 *          JS_GAIN_DEFAULT without adjustment capability.
 * 
 * @range 1 to 10
 * @default 4
 * @user Standard
 * 
 * @note More steps provide finer gain control but require more button presses
 * @warning Single step (1) disables gain adjustment functionality
 */
AP_Int8 numGainSettings;
```

#### JS_THR_GAIN

```cpp
/**
 * @param JS_THR_GAIN
 * @brief Throttle channel gain scaling factor
 * 
 * @details Additional gain multiplier applied specifically to throttle channel
 *          input. Gets combined with current JS gain setting to provide
 *          independent throttle sensitivity adjustment.
 * 
 * @range 0.5 to 4.0
 * @default 1.0f
 * @user Standard
 * 
 * @note Values > 1.0 increase throttle sensitivity relative to other axes
 * @warning High throttle gain may cause abrupt vertical movements
 */
AP_Float throttle_gain;
```

### Joystick Button Mapping

```cpp
/**
 * @brief Joystick button configuration array (BTN0_ through BTN31_)
 * 
 * @details ArduSub supports up to 32 configurable joystick buttons (BTN0-BTN31)
 *          with flexible function assignment. Each button can be configured for
 *          various submarine operations including lights, camera control,
 *          gain adjustment, and flight mode changes.
 * 
 * Button Configuration Groups:
 * - BTN0-BTN15: Standard joystick buttons 
 * - BTN16-BTN31: Extended buttons from MANUAL_CONTROL message
 * 
 * Common Button Functions:
 * - Lights control (brightness adjustment)
 * - Camera/gimbal control (pan, tilt, zoom)
 * - Gain adjustment (increase/decrease sensitivity)
 * - Flight mode switching
 * - Arm/disarm toggle
 * - Emergency functions
 * 
 * @note Each button group (BTNx_) contains multiple configuration parameters
 * @warning Verify button assignments match physical joystick layout
 * @see JSButton class documentation for detailed configuration options
 */
JSButton jbtn_0;   ///< Button 0 configuration
JSButton jbtn_1;   ///< Button 1 configuration
// ... (jbtn_2 through jbtn_31)
JSButton jbtn_31;  ///< Button 31 configuration
```

#### JS_LIGHTS_STEPS

```cpp
/**
 * @param JS_LIGHTS_STEPS
 * @brief Light brightness control steps
 * 
 * @details Number of discrete brightness steps between minimum and maximum
 *          light output when controlled via joystick buttons. More steps
 *          provide finer brightness control.
 * 
 * @range 1 to 10
 * @default 8
 * @units PWM
 * @user Standard
 * 
 * @note More steps provide smoother brightness transitions
 * @warning Single step provides only on/off control
 */
AP_Int16 lights_steps;
```

## Flight Mode Configuration

### Flight Mode Selection

```cpp
/**
 * @brief Flight mode channel assignments (FLTMODE1-6)
 * 
 * @details Six configurable flight modes selected by PWM ranges on the
 *          flight mode channel. Each mode provides different levels of
 *          automation and pilot assistance for various operational scenarios.
 * 
 * Available Flight Modes:
 * - 0: Stabilize - Basic attitude stabilization
 * - 1: Acro - Rate control for advanced maneuvering  
 * - 2: AltHold - Automatic depth holding
 * - 3: Auto - Autonomous mission execution
 * - 4: Guided - External guidance commands
 * - 7: Circle - Circular pattern flight
 * - 9: Surface - Emergency surface mode
 * - 16: PosHold - Position and depth holding
 * - 19: Manual - Direct motor control
 * - 20: Motor Detect - Motor configuration detection
 * - 21: SurfTrak - Surface tracking mode
 * 
 * PWM Ranges:
 * - FLTMODE1: PWM <= 1230
 * - FLTMODE2: 1230 < PWM <= 1360  
 * - FLTMODE3: 1360 < PWM <= 1490
 * - FLTMODE4: 1490 < PWM <= 1620
 * - FLTMODE5: 1620 < PWM <= 1749
 * - FLTMODE6: PWM >= 1750
 * 
 * @user Standard
 * @note Mode availability depends on sensor configuration and arming checks
 * @warning Ensure critical modes (Surface, Manual) are accessible in emergencies
 */
AP_Int8 flight_mode1;  ///< Flight mode for PWM <= 1230
AP_Int8 flight_mode2;  ///< Flight mode for 1230 < PWM <= 1360
AP_Int8 flight_mode3;  ///< Flight mode for 1360 < PWM <= 1490
AP_Int8 flight_mode4;  ///< Flight mode for 1490 < PWM <= 1620
AP_Int8 flight_mode5;  ///< Flight mode for 1620 < PWM <= 1749
AP_Int8 flight_mode6;  ///< Flight mode for PWM >= 1750
```

#### FLTMODE_CH

```cpp
/**
 * @param FLTMODE_CH
 * @brief RC channel for flight mode selection
 * 
 * @details Specifies which RC input channel is used for flight mode switching.
 *          Channel 0 disables RC flight mode switching, requiring mode changes
 *          via ground control station or joystick buttons.
 * 
 * @values 0:Disabled, 5:Channel5, 6:Channel6, 7:Channel7, 8:Channel8,
 *         9:Channel9, 10:Channel10, 11:Channel11, 12:Channel12,
 *         13:Channel13, 14:Channel14, 15:Channel15
 * @default 0 (Disabled)
 * @user Advanced
 * 
 * @note RC channel must be configured and calibrated for mode switching
 * @warning Disabled mode switching requires alternative control method
 */
AP_Int8 flight_mode_chan;
```

## Navigation and Mission Parameters  

### Waypoint Navigation

#### WP_YAW_BEHAVIOR  

```cpp
/**
 * @param WP_YAW_BEHAVIOR
 * @brief Yaw control behavior during autonomous missions
 * 
 * @details Controls how the autopilot manages vehicle heading during
 *          waypoint navigation and Return-to-Launch operations. Different
 *          behaviors optimize for mission requirements and operational efficiency.
 * 
 * @values 0:Never change yaw, 1:Face next waypoint, 2:Face next waypoint except RTL,
 *         3:Face along GPS course, 4:Correct crosstrack error
 * @default WP_YAW_BEHAVIOR_DEFAULT
 * @user Standard
 * 
 * Behavior Details:
 * - Never change yaw: Maintains manual heading control
 * - Face next waypoint: Points directly toward destination  
 * - Face along GPS course: Follows actual movement direction
 * - Correct crosstrack error: Adjusts heading to minimize path deviation
 * 
 * @note GPS course following provides smoothest navigation
 * @warning Fixed yaw may reduce navigation efficiency in current
 */
AP_Int8 wp_yaw_behavior;
```

#### XTRACK_ANG_LIM

```cpp
/**
 * @param XTRACK_ANG_LIM
 * @brief Crosstrack correction angle limit
 * 
 * @details Maximum allowed angle between current track and desired heading
 *          during waypoint navigation. Prevents excessive course corrections
 *          that could cause unstable navigation behavior.
 * 
 * @range 10 to 90 degrees
 * @default 45
 * @user Standard
 * 
 * @note Larger angles allow more aggressive course correction
 * @warning Excessive angles may cause navigation oscillation
 */
AP_Int8 xtrack_angle_limit;
```

## Acro Mode Parameters

### Acro Control Gains

```cpp
/**
 * @brief Acrobatic flight mode control parameters
 * 
 * @details Acro mode provides direct rate control for advanced maneuvering
 *          with optional training modes and expo curves for pilot assistance.
 *          These parameters tune the responsiveness and behavior characteristics.
 */

/**
 * @param ACRO_RP_P
 * @brief Acro roll and pitch P gain
 * 
 * @details Converts pilot roll and pitch stick inputs into desired rotation
 *          rates in ACRO and SPORT modes. Higher values produce faster
 *          rotation responses to pilot inputs.
 * 
 * @range 1 to 10
 * @default ACRO_RP_P
 * @user Standard
 * 
 * @note Higher gains provide more aggressive response but may reduce stability
 * @warning Excessive gains can cause oscillation or loss of control
 */
AP_Float acro_rp_p;

/**
 * @param ACRO_YAW_P  
 * @brief Acro yaw P gain
 * 
 * @details Converts pilot yaw input into desired yaw rotation rate.
 *          Independent of roll/pitch gains to allow different responsiveness
 *          for yaw axis control.
 * 
 * @range 1 to 10
 * @default ACRO_YAW_P
 * @user Standard
 */
AP_Float acro_yaw_p;

/**
 * @param ACRO_BAL_ROLL / ACRO_BAL_PITCH
 * @brief Acro balance return rates
 * 
 * @details Rate at which roll/pitch angles return to level when stick inputs
 *          are centered. Higher values cause faster return to level flight
 *          attitude, providing stability assistance.
 * 
 * @range 0 to 3
 * @increment 0.1
 * @default ACRO_BALANCE_ROLL / ACRO_BALANCE_PITCH
 * @user Advanced
 * 
 * @note Zero disables auto-leveling for pure rate control
 * @warning High values may interfere with intentional attitude holding
 */
AP_Float acro_balance_roll;
AP_Float acro_balance_pitch;

/**
 * @param ACRO_TRAINER
 * @brief Acro trainer assistance mode
 * 
 * @details Training assistance level for acro mode operation:
 *          - Disabled: Pure rate control without assistance
 *          - Leveling: Auto-leveling when sticks centered  
 *          - Leveling and Limited: Auto-leveling plus angle limits
 * 
 * @values 0:Disabled, 1:Leveling, 2:Leveling and Limited
 * @default ACRO_TRAINER_LIMITED (2)
 * @user Advanced
 * 
 * @note Training modes provide safety for learning acro flight
 * @warning Disabled mode requires advanced piloting skills
 */
AP_Int8 acro_trainer;

/**
 * @param ACRO_EXPO
 * @brief Acro exponential input curve
 * 
 * @details Exponential curve applied to roll/pitch inputs to provide
 *          fine control near center stick while maintaining high rates
 *          at full stick deflection.
 * 
 * @values 0:Disabled, 0.1:Very Low, 0.2:Low, 0.3:Medium, 0.4:High, 0.5:Very High
 * @default ACRO_EXPO_DEFAULT  
 * @user Advanced
 * 
 * @note Higher expo provides more precise control near center
 * @warning Excessive expo may reduce emergency maneuver authority
 */
AP_Float acro_expo;
```

## System Configuration Parameters

### ESC and Motor Control

#### RC_SPEED

```cpp
/**
 * @param RC_SPEED
 * @brief ESC update frequency
 * 
 * @details PWM update rate sent to Electronic Speed Controllers (ESCs).
 *          Higher frequencies provide smoother motor control but may cause
 *          compatibility issues with some ESC types.
 * 
 * @units Hz (Hertz)
 * @range 50 to 490 Hz
 * @increment 1
 * @default RC_SPEED_DEFAULT
 * @user Advanced
 * 
 * @note 50Hz for standard servos, 400Hz for modern ESCs
 * @warning Verify ESC compatibility before increasing frequency
 */
AP_Int16 rc_speed;
```

### Logging Configuration

#### LOG_BITMASK

```cpp
/**
 * @param LOG_BITMASK
 * @brief Data logging selection bitmask
 * 
 * @details 4-byte bitmap controlling which data types are logged to
 *          storage media. Each bit enables logging of specific message
 *          types for flight analysis and debugging.
 * 
 * @bitmask 0:ATTITUDE_FAST, 1:ATTITUDE_MED, 2:GPS, 3:PM, 4:CTUN, 5:NTUN,
 *          6:RCIN, 7:IMU, 8:CMD, 9:CURRENT, 10:RCOUT, 11:OPTFLOW, 12:PID,
 *          13:COMPASS, 14:INAV, 15:CAMERA, 17:MOTBATT, 18:IMU_FAST, 19:IMU_RAW
 * @default DEFAULT_LOG_BITMASK
 * @user Standard
 * 
 * Message Types:
 * - ATTITUDE_FAST/MED: Vehicle attitude at different rates
 * - GPS: Position and velocity data
 * - CTUN/NTUN: Control and navigation tuning data
 * - PID: PID controller internal states
 * - IMU_FAST/RAW: High-rate inertial sensor data
 * 
 * @note More logging provides better analysis but uses more storage
 * @warning Excessive logging may impact real-time performance
 */
AP_Int32 log_bitmask;
```

### Performance Monitoring

#### GCS_PID_MASK

```cpp
/**
 * @param GCS_PID_MASK
 * @brief PID tuning telemetry selection
 * 
 * @details Bitmask selecting which PID controllers send MAVLink PID_TUNING
 *          messages for real-time tuning and analysis via ground control station.
 * 
 * @bitmask 0:Roll, 1:Pitch, 2:Yaw
 * @default 0 (disabled)
 * @user Advanced
 * 
 * @note Enable during tuning sessions for real-time PID analysis
 * @warning PID telemetry increases communication bandwidth usage
 */
AP_Int16 gcs_pid_mask;
```

## Extended Parameters Class (ParametersG2)

### Class Overview

```cpp
/**
 * @brief Extended parameters class for additional ArduSub configuration
 * 
 * @details ParametersG2 provides expanded parameter storage beyond the
 *          primary Parameters class to avoid exceeding EEPROM key limits.
 *          Contains advanced features and subsystem configurations.
 * 
 * Key Features:
 * - Proximity sensor integration
 * - RC channel configuration  
 * - Servo output management
 * - Backup navigation origins
 * - Surface mode enhancements
 * - Actuator control system
 * 
 * @note G2 parameters use separate key space from primary parameters
 * @see var_info[] for complete parameter definitions
 */
class ParametersG2 {
public:
    ParametersG2(void);
    static const struct AP_Param::GroupInfo var_info[];
    
    // Extended parameter members documented below
};
```

### Backup Navigation Origin

```cpp
/**
 * @param ORIGIN_LAT / ORIGIN_LON / ORIGIN_ALT
 * @brief Backup EKF origin coordinates
 * 
 * @details Fallback navigation origin used when positioning systems
 *          (GPS, etc.) are unavailable. Provides reference point for
 *          relative navigation and prevents EKF initialization failures.
 * 
 * ORIGIN_LAT: Backup latitude in degrees
 * ORIGIN_LON: Backup longitude in degrees  
 * ORIGIN_ALT: Backup altitude MSL in meters
 * 
 * @units deg (latitude/longitude), m (altitude MSL)
 * @default 0 (requires manual configuration)
 * @user Standard
 * 
 * @note Essential for GPS-denied operation scenarios
 * @warning Incorrect origin coordinates cause navigation errors
 * @see EKF origin initialization procedures
 */
AP_Float backup_origin_lat;
AP_Float backup_origin_lon;
AP_Float backup_origin_alt;
```

### Surface Mode Enhancements

#### SFC_NOBARO_THST

```cpp
/**
 * @param SFC_NOBARO_THST
 * @brief Surface mode throttle when barometer unavailable
 * 
 * @details Throttle output percentage used in Surface mode when barometric
 *          depth sensor is not available or has failed. Provides emergency
 *          surface capability using fixed throttle output.
 * 
 * @units % (percentage of full throttle)
 * @range -100 to 100%
 * @default 10%
 * @user Standard
 * 
 * @note Positive values provide upward thrust for surfacing
 * @warning Requires manual surface detection without barometer feedback
 */
AP_Float surface_nobaro_thrust;
```

### Advanced Subsystems

#### Proximity Sensor Integration (PRX)

```cpp
/**
 * @group PRX
 * @brief Obstacle avoidance and proximity detection
 * 
 * @details Proximity sensor subsystem providing 360-degree obstacle detection
 *          for collision avoidance during autonomous and manual operation.
 *          Supports multiple sensor types and configurations.
 * 
 * @path ../libraries/AP_Proximity/AP_Proximity.cpp
 * @condition HAL_PROXIMITY_ENABLED
 * 
 * @note Enhances safety in confined spaces and around obstacles
 * @warning Requires proper sensor calibration and mounting
 */
#if HAL_PROXIMITY_ENABLED
AP_Proximity proximity;
#endif
```

#### RC Channel Configuration (RC)

```cpp  
/**
 * @group RC
 * @brief Radio control input channel configuration
 * 
 * @details Comprehensive RC input system supporting multiple protocols
 *          and channel configurations. Includes fail-safe settings,
 *          channel mapping, and protocol selection.
 * 
 * @path ../libraries/RC_Channel/RC_Channels_VarInfo.h
 * 
 * @note Submarine-specific RC configuration with 6DOF control
 * @warning Proper RC setup critical for safe manual operation
 */
RC_Channels_Sub rc_channels;
```

#### Servo Output Management (SERVO)

```cpp
/**
 * @group SERVO  
 * @brief Servo and actuator output control
 * 
 * @details Advanced servo output system managing PWM outputs for
 *          motors, lights, cameras, and auxiliary equipment.
 *          Provides function assignment and output limiting.
 * 
 * @path ../libraries/SRV_Channel/SRV_Channels.cpp
 * 
 * @note Manages all vehicle actuator outputs beyond basic motor control
 * @warning Incorrect servo configuration may cause equipment damage
 */
SRV_Channels servo_channels;
```

#### Actuator Control System

```cpp
/**
 * @group ACTUATOR
 * @brief Advanced actuator control and monitoring
 * 
 * @details Extended actuator control system providing independent
 *          control of auxiliary actuators like grippers, manipulators,
 *          and sampling equipment with position feedback and limits.
 * 
 * @path ../ArduSub/actuators.cpp
 * 
 * Features:
 * - Six independent actuator channels
 * - Position increment/decrement control
 * - Min/max position limits
 * - Center position commands
 * - Configurable step sizes
 * 
 * @note Enables precise control of scientific and work equipment
 * @warning Verify actuator limits match physical equipment constraints
 */
Actuators actuators;
```

## Parameter Validation and Safety

### Range Checking and Validation

```cpp
/**
 * @brief Parameter validation and range enforcement
 * 
 * @details The parameter system implements comprehensive validation to ensure
 *          all parameter values remain within safe operational ranges. Validation
 *          occurs during parameter loading, GCS updates, and runtime changes.
 * 
 * Validation Mechanisms:
 * - Compile-time range definitions in @Range tags
 * - Runtime bounds checking during parameter updates
 * - Sanity checks for interdependent parameters
 * - Default value substitution for invalid parameters
 * - Parameter consistency verification across subsystems
 * 
 * Safety Constraints:
 * - Speed limits prevent dangerous velocity commands
 * - Gain limits ensure stable control responses  
 * - Timeout values prevent excessive failsafe delays
 * - Angle limits protect against unstable attitudes
 * - Pressure/temperature thresholds prevent equipment damage
 * 
 * @note Invalid parameters automatically revert to safe defaults
 * @warning Parameter validation is critical for submarine safety
 */
```

### Parameter Migration and Version Compatibility

```cpp
/**
 * @brief Parameter migration system for firmware compatibility
 * 
 * @details Automatic parameter migration ensures compatibility when upgrading
 *          between firmware versions. The system handles parameter renames,
 *          relocations, and format changes transparently.
 * 
 * Migration Features:
 * - Automatic detection of parameter format versions
 * - Parameter name mapping for renamed parameters  
 * - Value conversion for changed parameter formats
 * - Default assignment for new parameters
 * - Backup parameter validation and recovery
 * 
 * Migration Tables:
 * - conversion_table[]: Maps old parameter names to new locations
 * - g2_conversions[]: Handles Parameters to ParametersG2 migration
 * - toplevel_conversions[]: Manages subsystem parameter moves
 * 
 * Version History:
 * - Battery parameters moved to AP_BattMonitor (Mar-2022)
 * - Fence parameters migrated to dedicated subsystem (Mar-2022)  
 * - GCS parameters consolidated under MAV_ prefix (Mar-2025)
 * - Serial manager parameters relocated (Feb-2024)
 * 
 * @note Migration preserves user configurations across upgrades
 * @warning Backup parameters before major version changes
 * @see load_parameters() for migration implementation details
 */

// Migration example for battery parameters
const AP_Param::ConversionInfo conversion_table[] = {
    { Parameters::k_param_fs_batt_voltage, 0, AP_PARAM_FLOAT, "BATT_LOW_VOLT" },
    { Parameters::k_param_fs_batt_mah,     0, AP_PARAM_FLOAT, "BATT_LOW_MAH" },
    // Additional conversions...
};
```

### Parameter Persistence and Storage

```cpp
/**
 * @brief Parameter storage and persistence mechanisms
 * 
 * @details Parameters are stored in non-volatile memory (EEPROM/Flash) with
 *          checksums and redundancy for reliable persistence across power cycles.
 *          The storage system handles wear leveling and corruption recovery.
 * 
 * Storage Architecture:
 * - Primary parameter block with checksum validation
 * - Backup parameter block for corruption recovery  
 * - Wear leveling to extend EEPROM lifespan
 * - Atomic updates to prevent partial writes
 * - Version metadata for migration tracking
 * 
 * Recovery Mechanisms:
 * - Automatic backup block restoration on corruption
 * - Default value substitution for missing parameters
 * - Factory reset capability for complete corruption
 * - Parameter integrity verification on every boot
 * 
 * Performance Characteristics:
 * - Parameter read: <100 microseconds
 * - Parameter write: <1 millisecond  
 * - Full parameter load: <500 milliseconds
 * - Storage wear leveling: >100,000 write cycles
 * 
 * @note Parameter changes are immediately persistent
 * @warning Power loss during parameter writes may cause corruption
 * @see StorageManager for low-level storage implementation
 */
```

## Submarine-Specific Safety Considerations

### Depth and Pressure Safety

```cpp
/**
 * @brief Depth-related safety parameters and constraints
 * 
 * @details Submarine operations require special attention to depth limits,
 *          pressure monitoring, and emergency surface procedures. These
 *          parameters configure critical safety systems for underwater operation.
 * 
 * Critical Safety Parameters:
 * - SURFACE_DEPTH: Surface reference for depth calculations
 * - SURFACE_MAX_THR: Prevents surface breaching with throttle limiting
 * - FS_PRESS_MAX: Pressure hull integrity monitoring
 * - FS_LEAK_ENABLE: Water ingress detection and response
 * - FS_TERRAIN_ENAB: Bottom collision avoidance
 * 
 * Emergency Procedures:
 * - Automatic surface mode activation on critical failures
 * - Depth hold during navigation system failures  
 * - Throttle limiting near surface to prevent breaching
 * - Pressure monitoring for hull integrity
 * 
 * Operational Constraints:
 * - Maximum safe operating depth (vehicle dependent)
 * - Minimum surface clearance for emergency ascent
 * - Pressure differential limits for hull protection
 * - Temperature limits for electronics protection
 * 
 * @note All depth-critical parameters require careful calibration
 * @warning Incorrect depth parameters can cause surface collision or loss
 */
```

### Failsafe System Integration

```cpp
/**
 * @brief Multi-layer failsafe system for submarine safety
 * 
 * @details ArduSub implements multiple independent failsafe mechanisms
 *          specifically designed for underwater vehicle operation where
 *          surface recovery may be the only safe option.
 * 
 * Failsafe Hierarchy:
 * 1. Communication Loss (GCS/Pilot): Surface or hold position
 * 2. Navigation Failure (EKF/GPS): Switch to backup navigation or surface  
 * 3. Leak Detection: Immediate emergency surface
 * 4. Pressure/Temperature: Warning with optional surface
 * 5. Power System: Battery monitoring with graduated responses
 * 6. Terrain Loss: Prevent bottom collision through surface mode
 * 
 * Failsafe Actions:
 * - Surface Mode: Emergency ascent to surface
 * - Depth Hold: Maintain current depth
 * - Position Hold: Maintain current 3D position
 * - Disarm: Disable all motors for safety
 * - Warn Only: Log event and notify operator
 * 
 * Configuration Guidelines:
 * - Always configure at least one reliable surface mode trigger
 * - Set conservative timeout values for communication failsafes
 * - Enable leak detection failsafe for hull integrity
 * - Monitor pressure and temperature for equipment protection
 * - Test all failsafe modes in safe shallow water
 * 
 * @note Multiple simultaneous failsafes resolved by priority system
 * @warning Disabled failsafes remove critical safety protections
 */
```

### Frame Configuration Safety

```cpp
/**
 * @brief Vehicle frame configuration and motor safety
 * 
 * @details Proper frame configuration is critical for stable and safe
 *          submarine operation. Incorrect configuration can cause inverted
 *          controls, unstable flight, or motor damage.
 * 
 * Supported Frame Types:
 * - BlueROV1: Original BlueROV frame with 6 thrusters
 * - Vectored: Standard vectored thrust configuration
 * - Vectored_6DOF: Full 6-degree-of-freedom control
 * - Vectored_6DOF_90: 6DOF with 90-degree thruster rotation
 * - SimpleROV variants: Simplified configurations for basic ROVs
 * - Custom: User-defined motor mixing
 * 
 * Safety Considerations:
 * - Frame type must exactly match physical hardware
 * - Motor directions must be verified after configuration
 * - Thrust limits should account for vehicle mass and buoyancy
 * - Emergency motor stopping must be immediately available
 * - Configuration changes require complete system reboot
 * 
 * Verification Procedures:
 * 1. Enable Motor Test mode in safe environment
 * 2. Verify each motor spins in correct direction
 * 3. Test attitude control response to stick inputs
 * 4. Confirm emergency stop functionality
 * 5. Validate thrust vectoring for 6DOF frames
 * 
 * @note Incorrect frame configuration can cause loss of vehicle
 * @warning Always verify motor configuration before water operations
 */
```

## Implementation Examples

### Parameter Access Patterns

```cpp
/**
 * @brief Parameter access and modification examples
 * 
 * @details Common patterns for accessing and modifying ArduSub parameters
 *          from user code, including safety checks and validation.
 */

// Reading parameter values
float current_surface_depth = g.surface_depth.get();
int8_t gcs_failsafe_action = g.failsafe_gcs.get();
float pilot_max_speed = g.pilot_speed.get();

// Writing parameter values with validation  
if (new_gain >= g.minGain.get() && new_gain <= g.maxGain.get()) {
    g.gain_default.set(new_gain);
    g.gain_default.save();  // Persist to EEPROM
}

// Accessing G2 parameters
float backup_lat = g2.backup_origin_lat.get();
float surface_thrust = g2.surface_nobaro_thrust.get();

// Parameter change notification
void Sub::parameters_update() {
    // Called when parameters change via GCS
    update_surface_throttle_limit();
    recalculate_navigation_limits();
    validate_failsafe_configuration();
}
```

### Custom Parameter Validation

```cpp
/**
 * @brief Custom parameter validation examples
 * 
 * @details Implementation patterns for adding custom parameter validation
 *          and interdependency checking for submarine-specific requirements.
 */

bool Sub::validate_submarine_parameters() {
    bool valid = true;
    
    // Ensure surface depth is negative (below atmospheric pressure)
    if (g.surface_depth.get() > 0) {
        gcs().send_text(MAV_SEVERITY_ERROR, "SURFACE_DEPTH must be <= 0");
        valid = false;
    }
    
    // Verify failsafe timeouts are reasonable
    if (g.failsafe_gcs_timeout.get() < 1.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GCS timeout very short");
    }
    
    // Check gain parameter consistency  
    if (g.gain_default.get() < g.minGain.get() || 
        g.gain_default.get() > g.maxGain.get()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Default gain outside limits");
        valid = false;
    }
    
    // Validate frame configuration for available motors
    if (g.frame_configuration.get() >= AP_Motors6DOF::SUB_FRAME_CUSTOM) {
        // Custom frames require additional validation
        valid &= validate_custom_frame_config();
    }
    
    return valid;
}
```

## Conclusion

The ArduSub parameter system provides comprehensive configuration management for underwater vehicle operations with robust safety features, validation, and persistence mechanisms. Proper parameter configuration is essential for safe and effective submarine operations.

### Key Safety Reminders

- Always configure multiple failsafe mechanisms
- Verify frame configuration matches physical hardware  
- Test all safety systems in controlled shallow water
- Backup parameter configurations before major changes
- Monitor pressure and temperature parameters for equipment protection
- Ensure surface recovery capability is always available

### Parameter Best Practices

- Use conservative timeout values for failsafe systems
- Enable comprehensive logging for post-flight analysis
- Configure joystick gains for safe and precise control
- Validate parameter interdependencies after changes
- Maintain parameter documentation for operational procedures

**Source Citations:**
- ArduSub/Parameters.h:11-468 - Parameter class definitions and enumeration
- ArduSub/Parameters.cpp:25-900 - Parameter implementations and @Param documentation  
- ArduSub/actuators.h:1-29 - Actuator control system interface
- Technical Specification Section 0 - Documentation requirements and templates
