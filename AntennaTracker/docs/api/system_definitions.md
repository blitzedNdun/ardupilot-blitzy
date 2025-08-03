# AntennaTracker System Definitions API

## Overview

The AntennaTracker system definitions provide comprehensive compile-time configuration, system constants, and version information for the ArduPilot AntennaTracker module. This documentation covers all preprocessor definitions, enumerations, constants, and build-time feature controls that define the system's behavior and capabilities.

**Architecture Integration**: The system definitions form the foundation layer of the AntennaTracker architecture, providing configuration defaults and system constants that are used throughout the tracking control algorithms, servo management, and communication systems.

**Sources**: This documentation covers definitions from:
- `AntennaTracker/config.h` - Compile-time configuration defaults and feature flags
- `AntennaTracker/defines.h` - System constants, enumerations, and logging definitions  
- `AntennaTracker/version.h` - Firmware version information and compatibility structures

---

## Configuration Definitions (config.h)

### MAVLink System Configuration

#### MAV_SYSTEM_ID
```cpp
#ifndef MAV_SYSTEM_ID
# define MAV_SYSTEM_ID          2
#endif
```

**Purpose**: Defines the default MAVLink system identifier for AntennaTracker communications.

**Default Value**: `2` (standard identifier for antenna tracker systems)

**Usage Context**: Used throughout the MAVLink communication subsystem to identify the tracker as a distinct system separate from the primary vehicle (typically system ID 1). This enables ground control stations to differentiate between vehicle telemetry and tracker status messages.

**Configuration Override**: Can be overridden at compile-time using `-DMAV_SYSTEM_ID=<value>` to support multiple tracker deployments or custom system configurations.

**Safety Considerations**: Must be unique within the MAVLink network to prevent message routing conflicts and ensure proper command targeting.

---

### RC Channel Mapping

#### CH_YAW
```cpp
#ifndef CH_YAW
# define CH_YAW        CH_1
#endif
```

**Purpose**: Maps the yaw (azimuth) control to RC input/output channel 1.

**Default Value**: `CH_1` (RC channel 1)

**Hardware Integration**: Connects the yaw servo control to the first RC channel, enabling direct manual control of azimuth rotation through the RC transmitter.

**Servo Output**: Also defines the output channel for yaw servo commands in manual mode operations.

#### CH_PITCH  
```cpp
#ifndef CH_PITCH
# define CH_PITCH      CH_2
#endif
```

**Purpose**: Maps the pitch (elevation) control to RC input/output channel 2.

**Default Value**: `CH_2` (RC channel 2)

**Hardware Integration**: Connects the pitch servo control to the second RC channel, enabling direct manual control of elevation angle through the RC transmitter.

**Servo Output**: Also defines the output channel for pitch servo commands in manual mode operations.

---

### Mechanical Angle Range Configuration

#### YAW_RANGE_DEFAULT
```cpp
#ifndef YAW_RANGE_DEFAULT
# define YAW_RANGE_DEFAULT 360
#endif
```

**Purpose**: Defines the default maximum yaw rotation range in degrees.

**Default Value**: `360` degrees (full rotation capability)

**Mechanical Limits**: Represents the total angular range available for yaw movement. A value of 360° indicates the tracker can perform complete rotations, while smaller values indicate mechanical limitations.

**Safety Enforcement**: Used by the servo control algorithms to enforce mechanical limits and prevent damage to the antenna mount hardware.

**Configuration Notes**: Must match the actual mechanical capabilities of the antenna mount. Common values include:
- `360°` - Full rotation capability with slip rings
- `270°` - Limited rotation with cable management
- `180°` - Basic left-right coverage

#### PITCH_MIN_DEFAULT
```cpp
#ifndef PITCH_MIN_DEFAULT
# define PITCH_MIN_DEFAULT -90
#endif
```

**Purpose**: Defines the default minimum pitch angle in degrees (maximum downward tilt).

**Default Value**: `-90` degrees (straight down)

**Mechanical Range**: Represents the lowest elevation angle the antenna can achieve. Negative values indicate downward tilt from the horizontal plane.

**Safety Limits**: Prevents servo commands that would exceed the mechanical downward travel limit, protecting the mount hardware from damage.

#### PITCH_MAX_DEFAULT
```cpp
#ifndef PITCH_MAX_DEFAULT
# define PITCH_MAX_DEFAULT 90
#endif
```

**Purpose**: Defines the default maximum pitch angle in degrees (maximum upward tilt).

**Default Value**: `90` degrees (straight up)

**Mechanical Range**: Represents the highest elevation angle the antenna can achieve. Positive values indicate upward tilt from the horizontal plane.

**Safety Limits**: Prevents servo commands that would exceed the mechanical upward travel limit, ensuring safe operation within hardware constraints.

---

### Tracking Behavior Configuration

#### TRACKING_TIMEOUT_MS
```cpp
#ifndef TRACKING_TIMEOUT_MS
# define TRACKING_TIMEOUT_MS               5000
#endif
```

**Purpose**: Defines the timeout period in milliseconds for considering vehicle tracking lost.

**Default Value**: `5000` milliseconds (5 seconds)

**Failsafe Integration**: Used to update armed/disarmed status LEDs when vehicle position updates are not received within the timeout period.

**System Behavior**: After timeout expiration:
- Armed/disarmed status LEDs reflect loss of vehicle tracking
- Tracker may enter scanning mode if configured
- Telemetry status indicates tracking loss condition

#### TRACKING_TIMEOUT_SEC
```cpp
#ifndef TRACKING_TIMEOUT_SEC
# define TRACKING_TIMEOUT_SEC              5.0f
#endif
```

**Purpose**: Floating-point version of the tracking timeout in seconds.

**Default Value**: `5.0` seconds

**Algorithm Integration**: Used by tracking algorithms that require floating-point timeout calculations for position estimation and vehicle state management.

#### DISTANCE_MIN_DEFAULT
```cpp
#ifndef DISTANCE_MIN_DEFAULT
# define DISTANCE_MIN_DEFAULT              5.0f
#endif
```

**Purpose**: Defines the minimum distance in meters below which targets are not tracked.

**Default Value**: `5.0` meters

**Safety Feature**: Prevents tracking of targets that are too close, which could cause:
- Erratic antenna movement due to rapid angle changes
- Potential collision with nearby obstacles
- Mechanical stress from high-speed servo movements

**Typical Use Cases**: Protects against tracking ground personnel, nearby vehicles, or other objects during takeoff and landing phases.

---

### Data Logging Configuration

#### DEFAULT_LOG_BITMASK
```cpp
#ifndef DEFAULT_LOG_BITMASK
# define DEFAULT_LOG_BITMASK \
    MASK_LOG_ATTITUDE | \
    MASK_LOG_GPS | \
    MASK_LOG_RCIN | \
    MASK_LOG_IMU | \
    MASK_LOG_RCOUT | \
    MASK_LOG_COMPASS | \
    MASK_LOG_CURRENT
#endif
```

**Purpose**: Defines the default set of data types to be logged during operation.

**Logging Categories**:
- `MASK_LOG_ATTITUDE` - Vehicle attitude estimation data
- `MASK_LOG_GPS` - GPS position and navigation data  
- `MASK_LOG_RCIN` - RC input channel values
- `MASK_LOG_IMU` - Inertial measurement unit data
- `MASK_LOG_RCOUT` - RC/servo output commands
- `MASK_LOG_COMPASS` - Compass heading measurements
- `MASK_LOG_CURRENT` - Battery current monitoring

**Storage Considerations**: The default mask balances comprehensive system monitoring with storage efficiency. Additional logging categories can be enabled through parameter configuration.

**Debug Applications**: Provides essential data for:
- Tracking performance analysis
- Servo control validation
- Navigation accuracy assessment
- System health monitoring

---

### Feature Control Flags

#### AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED
```cpp
#ifndef AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED
#define AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED 1
#endif
```

**Purpose**: Enables/disables the ability to set the tracker's home position through mission upload commands.

**Default Value**: `1` (enabled)

**Security Implications**: When enabled, allows ground control stations to remotely update the tracker's home position reference point through standard mission upload procedures.

**Operational Use**: Supports dynamic home position updates for:
- Mobile tracker deployments
- Operational area changes
- Home position corrections

**Disable Conditions**: May be disabled (`0`) for:
- Fixed installation trackers
- Security-sensitive deployments
- Simplified configuration requirements

---

## System Constants and Enumerations (defines.h)

### Servo Control Enumerations

#### ServoType
```cpp
enum ServoType {
    SERVO_TYPE_POSITION=0,
    SERVO_TYPE_ONOFF=1,
    SERVO_TYPE_CR=2
};
```

**Purpose**: Defines the available servo control modes for antenna positioning.

**Control Modes**:

**SERVO_TYPE_POSITION (0)**: 
- **Behavior**: Precision position control with PID feedback
- **Use Case**: Standard antenna tracking with accurate positioning
- **Control Method**: Closed-loop position control with angle feedback
- **Performance**: High accuracy, smooth motion, variable speed

**SERVO_TYPE_ONOFF (1)**:
- **Behavior**: Bang-bang control (full speed or stop)
- **Use Case**: Simple tracking systems with binary control
- **Control Method**: Full-speed movement toward target, stop when reached
- **Performance**: Fast response, potential oscillation, binary speed

**SERVO_TYPE_CR (2)**:
- **Behavior**: Continuous rotation servo control
- **Use Case**: Specialized servo hardware with continuous rotation capability
- **Control Method**: Speed and direction commands rather than position
- **Performance**: 360° rotation capability, speed-based control

**Configuration**: Separate servo type parameters control yaw and pitch servos independently (`servo_yaw_type`, `servo_pitch_type`).

#### AltSource
```cpp
enum AltSource {
    ALT_SOURCE_BARO=0,
    ALT_SOURCE_GPS=1,
    ALT_SOURCE_GPS_VEH_ONLY=2
};
```

**Purpose**: Defines altitude data sources for tracking calculations.

**Altitude Sources**:

**ALT_SOURCE_BARO (0)**:
- **Data Source**: Barometric pressure sensor
- **Accuracy**: High relative accuracy, subject to weather variations
- **Response**: Fast response to altitude changes
- **Use Case**: Precision altitude tracking in stable weather conditions

**ALT_SOURCE_GPS (1)**:
- **Data Source**: GPS altitude measurements
- **Accuracy**: Lower precision than barometric, but absolute reference
- **Response**: Slower update rate, immune to pressure changes
- **Use Case**: Long-term tracking, mixed pressure conditions

**ALT_SOURCE_GPS_VEH_ONLY (2)**:
- **Data Source**: GPS altitude from vehicle only (ignore tracker GPS altitude)
- **Accuracy**: Eliminates tracker altitude variations from calculations
- **Response**: Vehicle-dependent GPS quality
- **Use Case**: Mobile tracker installations, vehicle-relative tracking

#### PWMDisarmed
```cpp
enum class PWMDisarmed {
    ZERO = 0,
    TRIM,
};
```

**Purpose**: Defines PWM output behavior when the tracker is disarmed.

**Disarmed Behaviors**:

**ZERO (0)**:
- **Output**: 0 μs PWM output (servo power off)
- **Servo Response**: Servos become unpowered and may drift
- **Power Consumption**: Minimal power consumption
- **Use Case**: Power-critical applications, maintenance mode

**TRIM**:
- **Output**: Servo trim/center position PWM values
- **Servo Response**: Servos maintain center position with power
- **Power Consumption**: Normal servo holding power
- **Use Case**: Ready standby state, immediate response capability

---

### Control System Constants

#### SERVO_OUT_FILT_HZ
```cpp
#define SERVO_OUT_FILT_HZ               0.1f
```

**Purpose**: Defines the cutoff frequency for servo output low-pass filtering.

**Value**: `0.1` Hz

**Filter Characteristics**:
- **Time Constant**: ~1.6 seconds (1/(2π × 0.1))
- **Effect**: Smooths rapid servo command changes
- **Application**: Reduces mechanical stress and vibration

**Control Benefits**:
- Eliminates high-frequency noise in servo commands
- Reduces mechanical wear on servo gears
- Improves tracking smoothness
- Minimizes antenna vibration

**Tuning Considerations**: Lower values provide more smoothing but reduce response speed. Higher values improve response but may allow more mechanical stress.

#### G_Dt
```cpp
#define G_Dt                            0.02f
```

**Purpose**: Defines the control loop time step in seconds.

**Value**: `0.02` seconds (50 Hz update rate)

**Control System Integration**:
- Used by PID controllers for derivative and integral calculations
- Defines the fundamental control loop timing
- Ensures consistent timing-dependent calculations

**Performance Impact**:
- 50 Hz provides smooth tracking for typical antenna systems
- Matches servo response characteristics
- Balances performance with computational requirements

---

### Logging System Definitions

#### Log Event Bitmasks
```cpp
#define MASK_LOG_ATTITUDE               (1<<0)
#define MASK_LOG_GPS                    (1<<1)
#define MASK_LOG_RCIN                   (1<<2)
#define MASK_LOG_IMU                    (1<<3)
#define MASK_LOG_RCOUT                  (1<<4)
#define MASK_LOG_COMPASS                (1<<5)
#define MASK_LOG_CURRENT                (1<<6)
#define MASK_LOG_ANY                    0xFFFF
```

**Purpose**: Provides individual bitmask values for selective data logging control.

**Logging Categories**:

**MASK_LOG_ATTITUDE (1)**:
- **Content**: Vehicle attitude, tracker orientation, angle errors
- **Update Rate**: 50 Hz (matches control loop)
- **Use Case**: Tracking performance analysis, attitude control validation

**MASK_LOG_GPS (2)**:
- **Content**: GPS position, velocity, accuracy metrics
- **Update Rate**: 5-10 Hz (GPS-dependent)
- **Use Case**: Navigation analysis, position accuracy assessment

**MASK_LOG_RCIN (4)**:
- **Content**: RC input channel values, manual control inputs
- **Update Rate**: 50 Hz
- **Use Case**: Manual control analysis, RC system validation

**MASK_LOG_IMU (8)**:
- **Content**: Accelerometer, gyroscope, inertial sensor data
- **Update Rate**: 100+ Hz
- **Use Case**: Vibration analysis, sensor health monitoring

**MASK_LOG_RCOUT (16)**:
- **Content**: Servo output commands, PWM values
- **Update Rate**: 50 Hz  
- **Use Case**: Servo control validation, mechanical analysis

**MASK_LOG_COMPASS (32)**:
- **Content**: Compass heading, magnetic field measurements
- **Update Rate**: 10 Hz
- **Use Case**: Heading accuracy analysis, magnetic interference detection

**MASK_LOG_CURRENT (64)**:
- **Content**: Battery current, power consumption
- **Update Rate**: 10 Hz
- **Use Case**: Power analysis, battery life estimation

**MASK_LOG_ANY (0xFFFF)**:
- **Content**: All available logging categories
- **Storage Impact**: Maximum data logging rate
- **Use Case**: Comprehensive system analysis, debugging

#### Log Message Identifiers
```cpp
enum log_messages {
    LOG_V_BAR_MSG,
    LOG_V_POS_MSG,
};
```

**Purpose**: Enumerates specific log message types unique to the AntennaTracker.

**Message Types**:

**LOG_V_BAR_MSG**:
- **Content**: Vehicle barometric data (pressure, altitude)
- **Source**: Received from tracked vehicle via telemetry
- **Usage**: Vehicle altitude estimation, tracking calculations

**LOG_V_POS_MSG**:
- **Content**: Vehicle position data (latitude, longitude, altitude, velocity)
- **Source**: Received from tracked vehicle via telemetry  
- **Usage**: Target position logging, tracking performance analysis

**Note**: Limited to 32 total message types available to the vehicle. These represent tracker-specific additions to the standard ArduPilot logging message set.

---

## Version Information Structure (version.h)

### Inclusion Safety

#### FORCE_VERSION_H_INCLUDE Guard
```cpp
#ifndef FORCE_VERSION_H_INCLUDE
#error version.h should never be included directly. You probably want to include AP_Common/AP_FWVersion.h
#endif
```

**Purpose**: Prevents direct inclusion of version.h, enforcing proper inclusion through the AP_FWVersion.h interface.

**Architecture Reason**: Ensures version information is accessed through the standardized ArduPilot firmware version interface, maintaining consistency across all vehicle types.

**Correct Usage**: Include `AP_Common/AP_FWVersion.h` instead of directly including this file.

---

### Firmware Identification

#### THISFIRMWARE
```cpp
#define THISFIRMWARE "AntennaTracker V4.7.0-dev"
```

**Purpose**: Provides a human-readable firmware identification string.

**Format**: `"AntennaTracker V<major>.<minor>.<patch>-<type>"`

**Components**:
- **Product**: "AntennaTracker" - Identifies the specific ArduPilot vehicle type
- **Version**: "V4.7.0" - Semantic version number (major.minor.patch)
- **Type**: "dev" - Development/release type identifier

**Usage**: Displayed in ground control stations, logged in system startup messages, included in MAVLink HEARTBEAT messages.

---

### Structured Version Information

#### FIRMWARE_VERSION
```cpp
#define FIRMWARE_VERSION 4,7,0,FIRMWARE_VERSION_TYPE_DEV
```

**Purpose**: Provides machine-readable version information as a comma-separated tuple.

**Parsing**: Used by automated test scripts and build systems for version validation and compatibility checking.

**Components**:
- **Major**: `4` - Major version number (breaking changes)
- **Minor**: `7` - Minor version number (feature additions)  
- **Patch**: `0` - Patch version number (bug fixes)
- **Type**: `FIRMWARE_VERSION_TYPE_DEV` - Development type constant

#### Individual Version Components
```cpp
#define FW_MAJOR 4
#define FW_MINOR 7  
#define FW_PATCH 0
#define FW_TYPE FIRMWARE_VERSION_TYPE_DEV
```

**Purpose**: Provides individual access to version number components for compile-time conditional compilation and runtime version checks.

**Compile-Time Usage**: Enables conditional code compilation based on firmware version:
```cpp
#if FW_MAJOR >= 4 && FW_MINOR >= 7
    // New feature code
#endif
```

**Runtime Usage**: Allows version-dependent behavior and compatibility validation.

---

### Version Type Constants

Version types are defined in the included `ap_version.h` file and typically include:

- **FIRMWARE_VERSION_TYPE_DEV** - Development builds
- **FIRMWARE_VERSION_TYPE_ALPHA** - Alpha testing releases  
- **FIRMWARE_VERSION_TYPE_BETA** - Beta testing releases
- **FIRMWARE_VERSION_TYPE_RC** - Release candidate builds
- **FIRMWARE_VERSION_TYPE_OFFICIAL** - Official releases

---

## Cross-Reference Integration

### Build System Integration

The system definitions integrate with the ArduPilot build system through:

- **CMake Configuration**: Definitions can be overridden through CMake variables
- **Board-Specific Headers**: Hardware-specific configurations can override defaults
- **Feature Flags**: Conditional compilation based on enabled features
- **Parameter System**: Many definitions provide defaults for runtime parameters

### Parameter System Relationship

Many compile-time definitions provide defaults for runtime parameters:

| Definition | Parameter | Description |
|------------|-----------|-------------|
| `YAW_RANGE_DEFAULT` | `YAW_RANGE` | Maximum yaw rotation range |
| `PITCH_MIN_DEFAULT` | `PITCH_MIN` | Minimum pitch angle |
| `PITCH_MAX_DEFAULT` | `PITCH_MAX` | Maximum pitch angle |
| `DISTANCE_MIN_DEFAULT` | `DISTANCE_MIN` | Minimum tracking distance |
| `DEFAULT_LOG_BITMASK` | `LOG_BITMASK` | Data logging selection |

### Safety System Integration

The system definitions provide safety-critical limits and behaviors:

- **Mechanical Limits**: Angle range definitions prevent hardware damage
- **Timeout Values**: Tracking timeout definitions enable failsafe behaviors  
- **Distance Limits**: Minimum distance prevents erratic tracking behavior
- **Servo Types**: Control mode definitions ensure appropriate servo behavior

---

## Configuration Examples

### Basic Fixed Installation
```cpp
// Fixed antenna tracker with 270° yaw range
#define YAW_RANGE_DEFAULT 270
#define PITCH_MIN_DEFAULT -10
#define PITCH_MAX_DEFAULT 90
#define DISTANCE_MIN_DEFAULT 10.0f
```

### Mobile Tracker Configuration
```cpp
// Mobile tracker with mission upload capability
#define AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED 1
#define YAW_RANGE_DEFAULT 360
#define TRACKING_TIMEOUT_SEC 10.0f
```

### Power-Optimized Configuration
```cpp
// Minimal logging for power conservation
#define DEFAULT_LOG_BITMASK (MASK_LOG_ATTITUDE | MASK_LOG_GPS)
#define PWM_DISARMED_VALUE ZERO
```

### High-Performance Tracking
```cpp
// Fast response configuration
#define SERVO_OUT_FILT_HZ 0.5f
#define G_Dt 0.01f  // 100 Hz control loop
#define DISTANCE_MIN_DEFAULT 2.0f
```

---

## API Usage Guidelines

### Configuration Override Process

1. **Identify Requirements**: Determine which defaults need modification for your application
2. **Set Build Flags**: Use `-D<DEFINITION>=<VALUE>` compiler flags to override defaults
3. **Validate Ranges**: Ensure overridden values are within safe mechanical and operational limits
4. **Test Configuration**: Verify proper operation with new settings before deployment

### Version Compatibility Checking

```cpp
// Example version-dependent code
#if FW_MAJOR >= 4 && FW_MINOR >= 7
    // Use new tracking features
    enable_advanced_tracking();
#else
    // Fall back to basic tracking
    enable_basic_tracking();
#endif
```

### Safe Parameter Modification

```cpp
// Safe angle range validation
#if PITCH_MAX_DEFAULT <= PITCH_MIN_DEFAULT
    #error "Invalid pitch range: max must be greater than min"
#endif

#if YAW_RANGE_DEFAULT <= 0 || YAW_RANGE_DEFAULT > 360
    #error "Invalid yaw range: must be between 0 and 360 degrees"
#endif
```

---

## Related Documentation

- **[Tracker Class API](tracker_class.md)** - Main tracker implementation using these definitions
- **Parameter Reference** - Runtime parameters that use these defaults
- **Hardware Integration Guide** - Board-specific configuration examples
- **Build System Documentation** - Compile-time override procedures

---

**Warning**: Modifying system definitions affects fundamental tracker behavior and safety limits. Always validate changes through simulation and testing before deploying to operational systems.

**Note**: Version information should only be modified during official release processes. Development builds should maintain the `-dev` type suffix to distinguish from official releases.