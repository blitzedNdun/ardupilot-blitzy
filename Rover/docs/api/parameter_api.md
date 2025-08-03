# ArduRover Parameter System API Documentation

## Overview

The ArduRover parameter system provides comprehensive configuration management for all aspects of vehicle operation, from basic vehicle setup to advanced navigation and safety features. Built on the ArduPilot AP_Param framework, it offers persistent storage, validation, and migration capabilities while maintaining backward compatibility across firmware versions.

**Key Features:**
- Over 200 configurable parameters across multiple categories
- Hierarchical parameter organization with logical grouping
- EEPROM/Flash-based persistent storage with checksums
- Automatic parameter migration during firmware updates
- Comprehensive validation with range checking and sanity tests
- Real-time parameter modification with immediate effect validation

**Architecture:** The system employs a dual-structure approach with the main `Parameters` class handling core vehicle settings and `ParametersG2` providing extended functionality for advanced features and future expansion.

## Parameter System Architecture

### Core Classes Structure

#### Parameters Class
The primary parameter container implementing the fundamental vehicle configuration:

```cpp
class Parameters {
public:
    static const uint16_t k_format_version = 16;
    
    // Core parameter categories
    AP_Int32    log_bitmask;        // Data logging configuration
    AP_Float    speed_cruise;       // Target speed for autonomous modes
    AP_Int8     throttle_cruise;    // Base throttle percentage
    AP_Int8     fs_action;          // Failsafe response action
    AP_Float    fs_timeout;         // Failsafe trigger timeout
    // ... additional core parameters
};
```

**Purpose:** Contains essential parameters required for basic vehicle operation including logging, navigation speeds, failsafe settings, and flight mode configurations.

**Storage Format:** Parameters are stored using fixed enumeration keys (k_param_*) ensuring stable parameter addressing across firmware versions.

#### ParametersG2 Class
Extended parameter container for advanced features and subsystem-specific configurations:

```cpp
class ParametersG2 {
public:
    // Advanced subsystem integration
    RC_Channels_Rover rc_channels;      // RC input configuration
    SRV_Channels servo_channels;        // Servo output management
    AP_MotorsUGV motors;               // Motor control parameters
    AR_AttitudeControl attitude_control; // Attitude control tuning
    AR_WPNav_OA wp_nav;                // Waypoint navigation with obstacle avoidance
    
    // Vehicle-specific parameters
    AP_Float turn_radius;              // Vehicle turning characteristics
    AP_Float rtl_speed;                // Return-to-launch speed
    AP_Int8  frame_class;              // Vehicle frame type
    // ... additional extended parameters
};
```

**Purpose:** Provides expandable parameter space for complex subsystems, maintaining backward compatibility while enabling new feature development.

**Integration:** Uses AP_Param group info structure for hierarchical parameter organization and automatic initialization.

### Parameter Enumeration System

The parameter system uses a structured enumeration approach with logical key ranges:

| Key Range | Category | Description | Example Parameters |
|-----------|----------|-------------|-------------------|
| 0-39 | System Core | Format version, logging, reset controls | FORMAT_VERSION, LOG_BITMASK |
| 40-99 | Communication | Telemetry, GCS, serial configuration | GCS_PID_MASK, RSSI settings |
| 100-139 | Sensors | Arming, sensor configuration | ARMING parameters, compass |
| 140-149 | Power Management | Battery monitoring, voltage sensing | BATT parameters |
| 150-179 | Navigation | Speed control, waypoint behavior | CRUISE_SPEED, AUTO_TRIGGER_PIN |
| 180-209 | Failsafe | Safety systems, crash detection | FS_ACTION, FS_TIMEOUT |
| 210-234 | Flight Modes | Mode channel, mode assignments | MODE_CH, MODE1-MODE6 |
| 240-257 | Subsystems | AHRS, INS, barometer, camera | AHRS_, INS, BARO |

**Key Allocation Strategy:** Fixed key assignments prevent parameter conflicts during firmware upgrades and ensure consistent parameter addressing across different vehicle configurations.

## Parameter Storage and Retrieval Mechanisms

### AP_Param Integration

The parameter system integrates deeply with the ArduPilot AP_Param framework:

**Storage Backend:**
- **Primary Storage:** Internal Flash/EEPROM with wear leveling
- **Backup Strategy:** Dual-block redundancy with checksum validation
- **Capacity Management:** Dynamic allocation based on hardware capabilities
- **Persistence:** Parameters survive power cycles and firmware updates

**Access Patterns:**
```cpp
// Parameter retrieval
float cruise_speed = g.speed_cruise.get();

// Parameter modification with validation
g.speed_cruise.set_and_save(5.0f);  // Sets cruise speed to 5.0 m/s

// Range validation occurs automatically
g.throttle_cruise.set_and_save(150);  // Clamped to valid range [0,100]
```

### Parameter Validation Framework

#### Range Checking
All parameters include comprehensive validation:

```cpp
// Example from @Param tags in Parameters.cpp
// @Range: 0 100        - Minimum 0, Maximum 100
// @Increment: 0.1      - Step size for tuning
// @Units: m/s          - Physical units for display
```

**Validation Types:**
- **Range Validation:** Minimum/maximum bounds checking
- **Type Validation:** Data type consistency (int8, float, etc.)
- **Dependency Validation:** Cross-parameter consistency checks
- **Hardware Validation:** Platform-specific parameter limits

#### Default Value Handling
Parameters employ intelligent default management:

```cpp
// Static defaults from parameter definitions
GSCALAR(speed_cruise, "CRUISE_SPEED", CRUISE_SPEED),  // Uses #define default

// Frame-specific defaults set during initialization
if (is_balancebot()) {
    g2.crash_angle.set_default(30);  // BalanceBot-specific crash detection
}
```

**Default Strategy:**
- **Compile-time Defaults:** Safe operational values for first boot
- **Frame-specific Defaults:** Optimized values based on vehicle type
- **Parameter Migration:** Automatic updates during firmware upgrades

## Parameter Categories and Descriptions

### Core Vehicle Parameters

#### Logging Configuration
- **LOG_BITMASK**: Bitmap controlling onboard data logging
  - **Range:** 0 to 65535 (bitmask)
  - **Default:** Comprehensive logging for analysis
  - **Safety Implications:** Essential for post-flight analysis and debugging
  - **Configuration:** Enable all basic types (65535) on SD card systems

#### Speed Control Parameters
- **CRUISE_SPEED**: Target speed for autonomous navigation
  - **Range:** 0 to 100 m/s
  - **Units:** meters per second
  - **Default:** Vehicle-specific optimized value
  - **Usage:** Primary speed reference for AUTO, GUIDED, and RTL modes
  - **Tuning:** Start conservative, increase based on vehicle capabilities

- **CRUISE_THROTTLE**: Base throttle for cruise speed achievement
  - **Range:** 0 to 100 percent
  - **Default:** 50%
  - **Interaction:** Works with CRUISE_SPEED for closed-loop speed control
  - **Tuning:** Adjust based on vehicle weight and motor characteristics

#### Mode Configuration
- **MODE_CH**: RC channel for flight mode selection
  - **Range:** 1 to 16 (RC channel number)
  - **Default:** Channel 5
  - **Hardware Dependency:** Must correspond to physical RC channel

- **MODE1-MODE6**: Flight modes for different switch positions
  - **Values:** Manual(0), Acro(1), Steering(3), Hold(4), Loiter(5), Follow(6), Simple(7), Dock(8), Circle(9), Auto(10), RTL(11), SmartRTL(12), Guided(15)
  - **Default:** Manual mode for all positions
  - **Safety:** Ensure at least one manual mode for emergency control

### Failsafe System Parameters

#### Primary Failsafe Controls
- **FS_ACTION**: Response to failsafe conditions
  - **Values:** Nothing(0), RTL(1), Hold(2), SmartRTL or RTL(3), SmartRTL or Hold(4), Terminate(5), Loiter or Hold(6)
  - **Default:** Hold (2)
  - **Safety Critical:** Determines vehicle behavior during emergencies
  - **Selection Criteria:** Based on mission profile and safety requirements

- **FS_TIMEOUT**: Failsafe trigger delay
  - **Range:** 1 to 100 seconds
  - **Default:** 1.5 seconds
  - **Balance:** Short enough for safety, long enough to avoid false triggers
  - **Environmental Factors:** Consider RF environment and antenna quality

#### Communication Failsafes
- **FS_THR_ENABLE**: RC transmitter failsafe activation
  - **Values:** Disabled(0), Enabled(1), Continue Mission(2)
  - **Default:** System dependent
  - **Mission Impact:** Continue Mission allows autonomous completion

- **FS_GCS_ENABLE**: Ground Control Station failsafe
  - **Values:** Disabled(0), Enabled(1), Continue Mission(2)
  - **Default:** Disabled
  - **Application:** Critical for BVLOS (Beyond Visual Line of Sight) operations

#### EKF Failsafe Parameters
- **FS_EKF_ACTION**: Extended Kalman Filter failsafe response
  - **Values:** Disabled(0), Hold(1), Report Only(2)
  - **Default:** Hold (1)
  - **Technical:** Monitors navigation system health and accuracy

- **FS_EKF_THRESH**: EKF variance threshold for failsafe trigger
  - **Values:** Strict(0.6), Default(0.8), Relaxed(1.0)
  - **Default:** 0.8
  - **Tuning:** Strict for precision applications, relaxed for challenging environments

### Advanced Configuration Parameters (ParametersG2)

#### Vehicle Dynamics
- **TURN_RADIUS**: Vehicle turning radius at low speeds
  - **Range:** 0 to 10 meters
  - **Default:** 0.9 meters
  - **Application:** Affects path planning and obstacle avoidance
  - **Vehicle Dependency:** Varies significantly by frame size and steering mechanism

- **ACRO_TURN_RATE**: Maximum turn rate in Acro mode
  - **Range:** 0 to 360 degrees/second
  - **Default:** 180 deg/s
  - **Safety:** Limits maximum angular velocity for pilot control
  - **Tuning:** Balance responsiveness with stability

#### Frame Configuration
- **FRAME_CLASS**: Vehicle type classification
  - **Values:** Undefined(0), Rover(1), Boat(2), BalanceBot(3)
  - **Default:** Rover (1)
  - **Impact:** Affects control algorithms, sensor interpretation, and safety systems
  - **Selection:** Must match physical vehicle configuration

- **FRAME_TYPE**: Specialized frame geometry
  - **Values:** Undefined(0), Omni3(1), OmniX(2), OmniPlus(3), Omni3Mecanum(4)
  - **Default:** Undefined (0)
  - **Application:** Enables omnidirectional vehicles with specialized motor mixing
  - **Reboot Required:** Changes require system restart for motor configuration

### Navigation and Path Planning

#### Waypoint Navigation
- **WP_** prefix parameters: Comprehensive waypoint behavior control
  - **WP_RADIUS**: Waypoint acceptance radius
  - **WP_SPEED**: Waypoint approach speed
  - **WP_PIVOT_ANGLE**: Angle threshold for pivot turns
  - **Obstacle Avoidance Integration:** Real-time path modification for safety

#### Loiter Behavior
- **LOIT_TYPE**: Loiter approach behavior
  - **Values:** Forward/Reverse(0), Face Bow(1), Face Stern(2)
  - **Default:** Forward/Reverse (0)
  - **Application:** Controls vehicle orientation during position holding

- **LOIT_RADIUS**: Loiter acceptance radius
  - **Range:** 0 to 20 meters
  - **Default:** 2 meters
  - **Usage:** Defines acceptable position error during loiter operations

### Safety and Monitoring Parameters

#### Crash Detection
- **CRASH_ANGLE**: Pitch/roll angle limit for crash detection
  - **Range:** 0 to 60 degrees
  - **Default:** 0 (disabled)
  - **Frame Specific:** Automatically set to 30° for BalanceBots
  - **Safety Function:** Automatic disarm on vehicle rollover

#### Battery Management
- **BATT_** prefix parameters: Comprehensive power system monitoring
  - **Voltage Monitoring:** Multiple cell chemistry support
  - **Current Sensing:** Power consumption tracking
  - **Capacity Management:** Remaining energy estimation
  - **Failsafe Integration:** Automatic low-battery responses

## Parameter Loading, Saving, and Migration

### Initialization Sequence

The parameter system follows a structured initialization process:

```cpp
void Rover::load_parameters(void) {
    // 1. Load base parameters with format version checking
    AP_Vehicle::load_parameters(g.format_version, Parameters::k_format_version);
    
    // 2. Execute parameter conversions from previous versions
    AP_Param::convert_old_parameters(&conversion_table[0], ARRAY_SIZE(conversion_table));
    
    // 3. Set frame-specific flags for parameter validation
    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_ROVER);
    
    // 4. Configure default servo functions
    SRV_Channels::set_default_function(CH_1, SRV_Channel::k_steering);
    SRV_Channels::set_default_function(CH_3, SRV_Channel::k_throttle);
    
    // 5. Apply frame-specific defaults
    if (is_balancebot()) {
        g2.crash_angle.set_default(30);
    }
}
```

### Parameter Migration System

The conversion system ensures seamless firmware updates:

```cpp
const AP_Param::ConversionInfo conversion_table[] = {
    // Format: {old_key, old_index, param_type, "new_name"}
    {Parameters::k_param_battery_monitoring, 0, AP_PARAM_INT8, "BATT_MONITOR"},
    {Parameters::k_param_volt_div_ratio, 0, AP_PARAM_FLOAT, "BATT_VOLT_MULT"},
    {Parameters::k_param_compass_enabled_deprecated, 0, AP_PARAM_INT8, "COMPASS_ENABLE"},
    // ... additional conversions
};
```

**Migration Features:**
- **Automatic Detection:** Old parameter values automatically identified
- **Type Conversion:** Handles parameter type changes between versions
- **Default Preservation:** Maintains user customizations across updates
- **Rollback Safety:** Failed migrations revert to safe defaults

### Storage Management

#### EEPROM Layout
The parameter storage uses efficient space allocation:

- **Header Block:** Version information and validation checksums
- **Primary Block:** Current parameter values with CRC protection
- **Backup Block:** Secondary copy for corruption recovery
- **Migration Space:** Temporary storage during parameter conversion

#### Wear Leveling
To maximize EEPROM lifespan:
- **Write Minimization:** Only modified parameters trigger storage writes
- **Block Rotation:** Parameter locations rotate to distribute wear
- **Health Monitoring:** Track write cycles and predict maintenance needs

## Configuration Examples

### Basic Rover Setup
```python
# Essential parameters for a simple ground rover
FRAME_CLASS = 1        # Rover
CRUISE_SPEED = 2.0     # 2 m/s cruise speed
CRUISE_THROTTLE = 60   # 60% base throttle
MODE_CH = 5            # Mode switch on channel 5
MODE1 = 0              # Manual mode
MODE2 = 10             # Auto mode
MODE3 = 11             # RTL mode
FS_ACTION = 2          # Hold on failsafe
FS_TIMEOUT = 2.0       # 2-second failsafe delay
```

### Agricultural Sprayer Configuration
```python
# Configuration for precision agriculture application
FRAME_CLASS = 1        # Rover
CRUISE_SPEED = 1.5     # Slower speed for precision
WP_RADIUS = 0.5        # Tight waypoint accuracy
LOIT_RADIUS = 0.3      # Precise position holding
FS_GCS_ENABLE = 2      # Continue mission if GCS lost
LOG_BITMASK = 65535    # Full logging for field analysis

# Sprayer-specific parameters (G2 group)
SPRAY_ENABLE = 1       # Enable sprayer system
SPRAY_PUMP_RATE = 10   # Pump rate (ml/s)
SPRAY_SPINNER = 1      # Enable spinner for coverage
```

### Boat Configuration
```python
# Marine vessel setup
FRAME_CLASS = 2        # Boat
TURN_RADIUS = 5.0      # Large turning radius for boat
CRUISE_SPEED = 3.0     # Marine cruise speed
LOIT_TYPE = 1          # Always face bow toward target
FS_ACTION = 4          # SmartRTL or Hold for marine safety

# Marine-specific considerations
WNDVN_TYPE = 2         # Wind sensor for sailing
SAIL_ENABLE = 1        # Sailboat functions if applicable
```

### Balance Bot Configuration
```python
# Self-balancing robot setup
FRAME_CLASS = 3        # BalanceBot
BAL_PITCH_MAX = 12     # Maximum pitch angle (degrees)
BAL_PITCH_TRIM = 0.5   # Pitch trim offset
CRASH_ANGLE = 30       # Automatic crash detection
ACRO_TURN_RATE = 90    # Conservative turn rate

# Balance-specific tuning
ATC_BAL_P = 3.0        # Balance P gain
ATC_BAL_I = 6.0        # Balance I gain
ATC_BAL_D = 0.1        # Balance D gain
```

### Mission-Critical Autonomous Configuration
```python
# High-reliability autonomous operation
FS_GCS_ENABLE = 2      # Continue mission autonomously
FS_THR_ENABLE = 2      # Continue mission on RC loss
FS_TIMEOUT = 5.0       # Longer timeout to avoid false triggers
FS_EKF_ACTION = 1      # Hold on navigation system failure
ARMING_CHECK = 1       # Comprehensive pre-arm checks

# Navigation precision
WP_RADIUS = 1.0        # Moderate waypoint accuracy
WP_SPEED = 2.0         # Consistent navigation speed
GUIDED_OPTIONS = 64    # Enable S-curves for smooth paths
```

## Parameter Validation and Range Checking

### Validation Framework

The parameter system implements multi-layer validation:

#### Compile-Time Validation
```cpp
// Example from parameter definition
// @Range: 0 100          - Enforces 0-100 range
// @Increment: 0.1        - Defines tuning step size
// @Units: m/s            - Specifies physical units
GSCALAR(speed_cruise, "CRUISE_SPEED", CRUISE_SPEED),
```

#### Runtime Validation
```cpp
// Automatic range clamping during parameter setting
bool AP_Float::set_and_save(float value) {
    // Apply range limits from @Range annotation
    value = constrain_float(value, _min_value, _max_value);
    
    // Validate against hardware constraints
    if (!validate_hardware_constraints(value)) {
        return false;
    }
    
    // Store validated value
    _value = value;
    save();
    return true;
}
```

#### Cross-Parameter Validation
Certain parameters require consistency checking:

```cpp
// Example: Ensure failsafe timeout is reasonable for cruise speed
if (g.fs_timeout.get() < (g2.turn_radius.get() / g.speed_cruise.get() * 2)) {
    gcs().send_text(MAV_SEVERITY_WARNING, "FS_TIMEOUT may be too short for TURN_RADIUS and CRUISE_SPEED");
}
```

### Safety-Critical Parameter Ranges

#### Speed Parameters
- **CRUISE_SPEED**: 0-100 m/s (hardware and physics limited)
- **RTL_SPEED**: 0-100 m/s (must be achievable by vehicle)
- **SPEED_MAX**: 0-30 m/s (estimated automatically if zero)

#### Angle Parameters
- **CRASH_ANGLE**: 0-60° (balance between false positives and safety)
- **BAL_PITCH_MAX**: 0-15° (BalanceBot stability limit)
- **BAL_PITCH_TRIM**: -2-2° (small trim adjustments only)

#### Time Parameters
- **FS_TIMEOUT**: 1-100 seconds (balance safety with false triggers)
- **FS_GCS_TIMEOUT**: 2-120 seconds (longer for unreliable links)

## Integration with ArduPilot Ecosystem

### Ground Control Station Integration

Parameters integrate seamlessly with GCS applications:

**Mission Planner Integration:**
- Real-time parameter editing with validation feedback
- Parameter comparison between vehicles
- Bulk parameter loading/saving
- Parameter documentation lookup

**MAVLink Protocol Support:**
- PARAM_REQUEST_LIST: Enumerate all parameters
- PARAM_REQUEST_READ: Read specific parameter values
- PARAM_SET: Modify parameters with validation
- PARAM_VALUE: Parameter change notifications

### Build System Integration

The parameter system integrates with the ArduPilot build system:

```cpp
// Conditional compilation based on features
#if HAL_SPRAYER_ENABLED
    AP_SUBGROUPINFO(sprayer, "SPRAY_", 26, ParametersG2, AC_Sprayer),
#endif

#if AP_TORQEEDO_ENABLED
    AP_SUBGROUPINFO(torqeedo, "TRQ", 49, ParametersG2, AP_Torqeedo),
#endif
```

**Benefits:**
- **Memory Optimization:** Unused subsystems consume no parameter space
- **Feature Gating:** Parameters only available when relevant features compiled
- **Platform Adaptation:** Parameter sets automatically adapt to hardware capabilities

### Documentation Generation

Parameter documentation is automatically generated from @Param tags:

```cpp
// @Param: CRUISE_SPEED
// @DisplayName: Target cruise speed in auto modes
// @Description: The target speed in auto missions.
// @Units: m/s
// @Range: 0 100
// @Increment: 0.1
// @User: Standard
```

**Generated Content:**
- **Parameter Reference:** Complete parameter listing with descriptions
- **Range Information:** Valid values and tuning increments
- **User Classification:** Standard, Advanced, or Developer access levels
- **Cross-References:** Related parameters and subsystems

## Advanced Features

### Parameter Groups and Inheritance

The G2 parameter system enables logical parameter grouping:

```cpp
// RC channel configuration group
// @Group: RC
// @Path: ../libraries/RC_Channel/RC_Channels_VarInfo.h
AP_SUBGROUPINFO(rc_channels, "RC", 4, ParametersG2, RC_Channels_Rover),

// Motor control group
// @Group: MOT_
// @Path: ../libraries/AR_Motors/AP_MotorsUGV.cpp
AP_SUBGROUPINFO(motors, "MOT_", 8, ParametersG2, AP_MotorsUGV),
```

**Advantages:**
- **Logical Organization:** Related parameters grouped together
- **Namespace Management:** Prefixes prevent parameter name conflicts
- **Subsystem Isolation:** Changes to one group don't affect others

### Dynamic Parameter Updates

Many parameters take effect immediately:

```cpp
// Speed changes apply to current mission
g.speed_cruise.set_and_save(new_speed);
// Navigation system automatically adopts new target speed

// Failsafe changes update monitoring systems
g.fs_timeout.set_and_save(new_timeout);
// Failsafe timers reset with new threshold
```

**Update Categories:**
- **Immediate Effect:** Speed, timeout, and control parameters
- **Next Mode Change:** Flight mode and sensor configurations
- **Reboot Required:** Hardware assignments and frame types

### Parameter Scripting Support

ArduPilot's Lua scripting can access parameters:

```lua
-- Read current cruise speed
local current_speed = param:get("CRUISE_SPEED")

-- Modify parameter with validation
if param:set_and_save("CRUISE_SPEED", 3.0) then
    gcs:send_text(0, "Speed updated to 3.0 m/s")
else
    gcs:send_text(0, "Speed update failed - out of range")
end
```

## Troubleshooting and Diagnostics

### Common Parameter Issues

#### Parameter Not Saving
**Symptoms:** Parameter changes lost after reboot
**Causes:** 
- EEPROM corruption or wear
- Invalid parameter range
- Hardware write protection

**Solutions:**
- Perform parameter factory reset
- Check parameter ranges against documentation
- Verify hardware EEPROM functionality

#### Unexpected Behavior After Parameter Change
**Symptoms:** Vehicle behaves differently than expected
**Causes:**
- Parameter interaction effects
- Cached values not updated
- Related parameters need adjustment

**Solutions:**
- Review all related parameters in the same group
- Perform system restart if parameter marked as reboot-required
- Check parameter interaction documentation

### Parameter Validation Diagnostics

The system provides comprehensive diagnostic feedback:

```cpp
// Parameter validation logging
if (!parameter_valid) {
    gcs().send_text(MAV_SEVERITY_ERROR, 
        "Parameter %s value %.2f outside range [%.2f, %.2f]", 
        param_name, value, min_val, max_val);
}

// Cross-parameter warnings
if (g.fs_timeout.get() < recommended_minimum) {
    gcs().send_text(MAV_SEVERITY_WARNING,
        "FS_TIMEOUT %.1fs may be too short for vehicle dynamics",
        g.fs_timeout.get());
}
```

## Performance Considerations

### Memory Usage
- **Static Allocation:** All parameters allocated at compile time
- **Memory Efficiency:** Packed structures minimize RAM usage
- **Cache Friendly:** Frequently accessed parameters grouped together

### Storage Performance
- **Write Optimization:** Only modified parameters written to EEPROM
- **Read Caching:** Active parameters cached in RAM
- **Wear Leveling:** Write distribution extends EEPROM life

### Runtime Impact
- **Parameter Access:** Direct memory access for active parameters
- **Validation Overhead:** Minimal CPU impact during normal operation
- **Storage Operations:** Background writes don't affect real-time loops

## Cross-References and Related Documentation

### ArduPilot Documentation
- **ArduRover Home:** Complete vehicle setup and configuration guides
- **Parameter List:** Comprehensive parameter reference with current values
- **Failsafe Documentation:** Detailed safety system configuration
- **Mission Planning:** Parameter integration with autonomous missions

### Developer Resources
- **AP_Param Library:** Core parameter system implementation
- **Parameter Conversion:** Migration system for firmware updates
- **Build System:** Conditional parameter compilation
- **MAVLink Integration:** Parameter protocol implementation

### Hardware Integration
- **Supported Hardware:** Compatible flight controllers and peripherals
- **Sensor Integration:** Parameter requirements for different sensors
- **Motor Configuration:** Parameters for various drive systems
- **Power Management:** Battery monitoring and safety parameters

### Community Resources
- **ArduPilot Forum:** Community support and parameter discussions
- **Parameter File Sharing:** Community-contributed configurations
- **Troubleshooting Guides:** Common parameter issues and solutions
- **Tutorial Videos:** Visual guides for parameter configuration

---

*This documentation reflects the ArduRover parameter system as implemented in the current codebase. Parameter availability and ranges may vary based on hardware configuration and enabled features. Always refer to the latest parameter reference for your specific firmware version.*