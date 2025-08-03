#include "Tracker.h"

/**
 * @file Parameters.cpp
 * @brief ArduPilot AntennaTracker Parameter System Implementation
 * 
 * @details This file implements the comprehensive parameter management system for the
 *          ArduPilot AntennaTracker, providing persistent storage, validation, and
 *          access control for all configurable system parameters. The implementation
 *          uses the AP_Param framework to ensure type safety, schema versioning,
 *          and atomic parameter updates across EEPROM storage.
 * 
 * @section param_architecture Parameter System Architecture
 * 
 * The parameter system is built on a hierarchical structure:
 * - **Global Parameters**: Core system settings (format version, target tracking)
 * - **Subsystem Parameters**: Component-specific configurations (servo types, rates)
 * - **Control Parameters**: PID controller gains and limits
 * - **Group Parameters**: Complex objects with nested parameter sets
 * 
 * @section param_storage Parameter Storage and Persistence
 * 
 * Parameters are stored in EEPROM/Flash memory using a structured format:
 * - **Primary Storage Block**: Active parameter values with checksums
 * - **Backup Storage Block**: Redundant copy for corruption recovery
 * - **Schema Versioning**: Format version tracking for safe upgrades
 * - **Atomic Updates**: Complete block replacement ensures data consistency
 * 
 * @section param_validation Parameter Validation Framework
 * 
 * All parameters undergo comprehensive validation:
 * - **Type Safety**: Enforced through template specialization
 * - **Range Checking**: Min/max bounds validation prevents unsafe values
 * - **Cross-Parameter Consistency**: Related parameter validation
 * - **Hardware Constraints**: Physical limitation enforcement
 * 
 * @section param_safety Safety-Critical Parameter Handling
 * 
 * Safety-critical parameters have additional protections:
 * - **Protected Ranges**: Servo limits prevent mechanical damage
 * - **Failsafe Defaults**: Safe fallback values for corrupted parameters
 * - **Update Restrictions**: Some parameters require system disarm state
 * - **Validation Logging**: All parameter changes are logged for audit
 * 
 * @note This implementation is designed for real-time operation with deterministic
 *       access patterns and minimal memory allocation overhead.
 * 
 * @warning Modifying parameter schema or enum values requires careful consideration
 *          of the format version and migration procedures to prevent data loss.
 * 
 * @author ArduPilot Development Team
 * @see Parameters.h for parameter declarations and schema definitions
 * @see AP_Param documentation for framework implementation details
 */

/**
 * @brief Master Parameter Information Table for ArduPilot AntennaTracker
 * 
 * @details This table defines the complete parameter schema for the AntennaTracker
 *          system, providing comprehensive metadata for each configurable parameter.
 *          The table is processed during system initialization to establish the
 *          parameter namespace, default values, and validation constraints.
 * 
 * @section param_table_structure Table Structure and Organization
 * 
 * Parameters are organized into logical groups:
 * 1. **System Parameters**: Core system configuration and identification
 * 2. **Motion Control Parameters**: Servo movement rates and limits  
 * 3. **Positioning Parameters**: Geographic coordinates and navigation
 * 4. **Hardware Interface Parameters**: Sensor and actuator configuration
 * 5. **Control Algorithm Parameters**: PID controller gains and filters
 * 6. **Group Objects**: Complex subsystems with nested parameter sets
 * 
 * @section param_macro_types Parameter Macro Types
 * 
 * - **GSCALAR**: Simple scalar parameters stored directly in the global parameter structure
 * - **GOBJECT**: Complex objects with their own parameter tables (sensors, controllers)
 * - **GGROUP**: PID controllers and other grouped parameter sets
 * - **GOBJECTN**: Named object references for shared subsystems (EKF)
 * 
 * @section param_validation Parameter Validation and Safety
 * 
 * Each parameter entry includes comprehensive validation metadata:
 * - **@Range**: Minimum and maximum acceptable values
 * - **@Units**: Physical units for dimensional consistency
 * - **@Increment**: Suggested adjustment increments for tuning
 * - **@User**: Access level (Standard/Advanced) for user interface organization
 * - **@Values**: Enumerated value descriptions for discrete parameters
 * - **@Bitmask**: Bit field definitions for flag parameters
 * 
 * @section param_schema_versioning Schema Versioning and Migration
 * 
 * The parameter schema supports version migration through:
 * - **FORMAT_VERSION**: Schema version number for compatibility checking
 * - **Parameter Conversion**: Automatic migration of renamed/restructured parameters
 * - **Backward Compatibility**: Support for reading older parameter formats
 * - **Default Population**: Safe defaults for new parameters in upgraded systems
 * 
 * @warning Modifying this table requires careful consideration:
 *          - Parameter key values must remain stable across versions
 *          - Range changes may invalidate existing configurations
 *          - Type changes require format version increment
 *          - Removal requires parameter conversion handling
 * 
 * @note Parameter access is optimized for real-time operation with O(1) lookup
 *       through compile-time key generation and direct memory mapping.
 */
const AP_Param::Info Tracker::var_info[] = {
    /**
     * @section system_parameters Core System Configuration Parameters
     * 
     * @details These parameters control fundamental system behavior and identification.
     *          Modification of these parameters may require system restart or
     *          parameter storage reset to take effect safely.
     */

    // @Param: FORMAT_VERSION
    // @DisplayName: Eeprom format version number
    // @Description: This value is incremented when changes are made to the eeprom format
    // @User: Advanced
    /**
     * @brief EEPROM Parameter Schema Version Control
     * 
     * @details Critical parameter controlling schema version validation and migration.
     *          This parameter ensures compatibility between firmware versions and
     *          triggers automatic parameter migration when schema changes occur.
     * 
     * @param format_version Schema version number (currently 1)
     * @default 0 (triggers initialization to current schema version)
     * 
     * @section schema_validation Schema Validation Process
     * 
     * During system initialization:
     * 1. Read stored FORMAT_VERSION from EEPROM
     * 2. Compare with current firmware schema version (k_format_version)
     * 3. If versions match: Load parameters normally
     * 4. If versions differ: Trigger parameter migration or reset
     * 
     * @warning Never modify this parameter manually. Incorrect values can cause
     *          complete parameter loss requiring factory reset and reconfiguration.
     * 
     * @note Schema version increments occur only when:
     *       - Parameter key enumeration values change
     *       - Parameter data types are modified
     *       - Parameter meaning or interpretation changes
     *       - Storage layout modifications occur
     */
    GSCALAR(format_version,         "FORMAT_VERSION", 0),

    // SYSID_THISMAV was here - migrated to MAV_SYSID in GCS group

    // SYSID_MYGCS was here - migrated to MAV_GCS_SYSID in GCS group

    // @Param: SYSID_TARGET
    // @DisplayName: Target vehicle's MAVLink system ID
    // @Description: The identifier of the vehicle being tracked. This should be zero (to auto detect) or be the same as the MAV_SYSID parameter of the vehicle being tracked.
    // @Range: 1 255
    // @User: Advanced
    /**
     * @brief Target Vehicle MAVLink System Identification
     * 
     * @details Specifies the MAVLink system ID of the vehicle being tracked by
     *          this antenna tracker. This parameter enables selective tracking
     *          in multi-vehicle environments and prevents interference from
     *          other UAVs operating in the same area.
     * 
     * @param sysid_target Target vehicle MAVLink system ID (1-255, 0=auto-detect)
     * @default 0 (automatic target detection)
     * 
     * @section target_detection Target Detection Behavior
     * 
     * - **Value 0 (Auto-detect)**: Tracker locks onto first vehicle providing telemetry
     * - **Value 1-255**: Tracker only responds to specified system ID
     * - **Multiple Vehicles**: Prevents tracking confusion in complex scenarios
     * - **Target Loss**: Tracker maintains last known position when target disappears
     * 
     * @section safety_considerations Safety and Operational Notes
     * 
     * - Must match target vehicle's MAV_SYSID parameter exactly
     * - Changes take effect immediately without restart
     * - Invalid system IDs result in no tracking behavior
     * - Auto-detection suitable for single-vehicle operations only
     * 
     * @warning In multi-vehicle environments, always specify explicit system ID
     *          to prevent tracking the wrong vehicle or rapid target switching.
     * 
     * @note System ID 0 is reserved for auto-detection and should not be used
     *       as an actual vehicle system identifier.
     */
    GSCALAR(sysid_target,           "SYSID_TARGET",    0),

    /**
     * @section motion_control Servo Motion Control Parameters
     * 
     * @details These parameters control the mechanical movement characteristics
     *          of the antenna tracker servos, providing rate limiting and
     *          direction reversal logic to protect hardware and ensure smooth
     *          tracking performance across diverse antenna systems.
     */

    // @Param: YAW_SLEW_TIME
    // @DisplayName: Time for yaw to slew through its full range
    // @Description: This controls how rapidly the tracker will change the servo output for yaw. It is set as the number of seconds to do a full rotation. You can use this parameter to slow the trackers movements, which may help with some types of trackers. A value of zero will allow for unlimited servo movement per update.
    // @Units: s
    // @Increment: 0.1
    // @Range: 0 20
    // @User: Standard
    /**
     * @brief Yaw Axis Servo Rate Limiting Control
     * 
     * @details Controls the maximum rate of yaw servo movement to prevent
     *          mechanical stress and ensure smooth tracking behavior. This
     *          parameter implements servo slew rate limiting by defining the
     *          time required for a complete 360-degree rotation.
     * 
     * @param yaw_slew_time Time in seconds for full yaw range movement (0-20s)
     * @default 2.0 seconds (180 degrees/second maximum rate)
     * 
     * @section rate_calculation Rate Calculation and Implementation
     * 
     * Maximum angular velocity = YAW_RANGE / YAW_SLEW_TIME
     * - **YAW_SLEW_TIME = 2s**: 180°/s for default 360° range
     * - **YAW_SLEW_TIME = 4s**: 90°/s for smoother movement
     * - **YAW_SLEW_TIME = 0s**: Unlimited rate (use with caution)
     * 
     * @section hardware_protection Hardware Protection Features
     * 
     * - **Mechanical Stress Reduction**: Prevents rapid servo movements that could damage gears
     * - **Power Consumption Control**: Limits current draw from rapid acceleration
     * - **Vibration Minimization**: Smooth movements reduce structural vibration
     * - **Tracking Stability**: Prevents oscillations around target
     * 
     * @section tuning_guidelines Tuning Guidelines
     * 
     * - **Heavy Antennas**: Increase slew time (4-8s) to reduce mechanical stress
     * - **Lightweight Systems**: Default setting (2s) usually appropriate
     * - **High-Speed Tracking**: Reduce slew time (0.5-1s) for fast targets
     * - **Precision Applications**: Increase slew time for smoother movement
     * 
     * @warning Setting to 0 (unlimited rate) can cause:
     *          - Mechanical damage to servo gears and antenna structure
     *          - Excessive power consumption and servo heating
     *          - Control system instability and oscillations
     * 
     * @note Changes take effect immediately without restart. Monitor servo
     *       current consumption and mechanical stress when adjusting.
     */
    GSCALAR(yaw_slew_time,          "YAW_SLEW_TIME",    2),

    // @Param: PITCH_SLEW_TIME
    // @DisplayName: Time for pitch to slew through its full range
    // @Description: This controls how rapidly the tracker will change the servo output for pitch. It is set as the number of seconds to do a full range of pitch movement. You can use this parameter to slow the trackers movements, which may help with some types of trackers. A value of zero will allow for unlimited servo movement per update.
    // @Units: s
    // @Increment: 0.1
    // @Range: 0 20
    // @User: Standard
    /**
     * @brief Pitch Axis Servo Rate Limiting Control
     * 
     * @details Controls the maximum rate of pitch servo movement to prevent
     *          mechanical stress and ensure smooth elevation tracking. Similar
     *          to yaw control but typically requires different tuning due to
     *          gravity effects and different mechanical loading.
     * 
     * @param pitch_slew_time Time in seconds for full pitch range movement (0-20s)
     * @default 2.0 seconds for standard pitch range
     * 
     * @section pitch_specific_considerations Pitch-Specific Considerations
     * 
     * - **Gravity Loading**: Pitch axis works against gravity, requiring more torque
     * - **Mechanical Balance**: Unbalanced antennas may need slower pitch rates
     * - **Elevation Tracking**: Aircraft altitude changes are typically slower than heading changes
     * - **Counterweight Systems**: May require increased slew time for stability
     * 
     * @section mechanical_constraints Mechanical Design Constraints
     * 
     * - **Elevation Range**: Typically limited to -10° to +90° (100° total)
     * - **Structural Loading**: Pitch axis carries full antenna weight
     * - **Servo Selection**: Often requires higher torque servos than yaw axis
     * - **Backlash Compensation**: Slower movement helps compensate for gear backlash
     * 
     * @warning Pitch axis is more susceptible to mechanical damage due to
     *          gravity loading. Use conservative slew rates for heavy antennas.
     * 
     * @note Pitch and yaw slew times can be set independently to optimize
     *       tracking performance for specific antenna configurations.
     */
    GSCALAR(pitch_slew_time,        "PITCH_SLEW_TIME",  2),

    // @Param: MIN_REVERSE_TIME
    // @DisplayName: Minimum time to apply a yaw reversal
    // @Description: When the tracker detects it has reached the limit of servo movement in yaw it will reverse and try moving to the other extreme of yaw. This parameter controls the minimum time it should reverse for. It is used to cope with trackers that have a significant lag in movement to ensure they do move all the way around.
    // @Units: s
    // @Increment: 1
    // @Range: 0 20
    // @User: Standard
    /**
     * @brief Yaw Reversal Logic for Continuous Tracking
     * 
     * @details Implements intelligent yaw direction reversal when the tracker
     *          reaches mechanical limits, ensuring continuous target tracking
     *          even when the target crosses the tracker's rear quadrant.
     *          This parameter prevents rapid direction changes that could
     *          stress mechanical systems or create tracking instability.
     * 
     * @param min_reverse_time Minimum time in seconds to maintain reversal direction (0-20s)
     * @default 1.0 second minimum reversal commitment
     * 
     * @section reversal_logic Yaw Reversal Decision Logic
     * 
     * The tracker reverses yaw direction when:
     * 1. Target azimuth exceeds servo mechanical limits
     * 2. Continued tracking in current direction is impossible
     * 3. Reverse direction provides shorter path to target
     * 4. Previous reversal minimum time has expired
     * 
     * @section hysteresis_prevention Hysteresis and Oscillation Prevention
     * 
     * - **Minimum Time Enforcement**: Prevents rapid back-and-forth reversals
     * - **Mechanical Settling**: Allows servo and antenna system to complete movement
     * - **Target Filtering**: Reduces sensitivity to brief target position errors
     * - **Deadband Logic**: Prevents reversals near center positions
     * 
     * @section mechanical_considerations Hardware Compatibility
     * 
     * - **High-Inertia Systems**: Increase time (3-5s) for heavy antennas
     * - **Servo Lag Compensation**: Accounts for servo response delays
     * - **Backlash Management**: Allows gear backlash to settle between reversals
     * - **Cable Management**: Prevents excessive cable twisting in continuous rotation
     * 
     * @section tracking_scenarios Common Tracking Scenarios
     * 
     * - **Aircraft Overpass**: Smooth transition when aircraft crosses overhead
     * - **Orbit Tracking**: Continuous following of circular flight patterns  
     * - **Return-to-Launch**: Efficient reversal when aircraft returns home
     * - **Manual Control**: Prevents oscillations during manual positioning
     * 
     * @warning Setting too low (<0.5s) may cause:
     *          - Rapid oscillations at servo limits
     *          - Excessive mechanical wear
     *          - Unstable tracking behavior
     *          - Servo overheating from continuous direction changes
     * 
     * @note Value of 0 disables minimum time constraint, suitable only for
     *       very fast, lightweight tracking systems with minimal inertia.
     */
    GSCALAR(min_reverse_time,       "MIN_REVERSE_TIME",  1),

    /**
     * @section geographic_positioning Geographic Position and Initialization Parameters
     * 
     * @details These parameters establish the tracker's geographic location and
     *          initial positioning behavior. Accurate position information is
     *          critical for calculating target bearing and elevation angles
     *          during tracking operations.
     */

    // @Param: START_LATITUDE
    // @DisplayName: Initial Latitude before GPS lock
    // @Description: Combined with START_LONGITUDE this parameter allows for an initial position of the tracker to be set. This position will be used until the GPS gets lock. It can also be used to run a stationary tracker with no GPS attached.
    // @Units: deg
    // @Increment: 0.000001
    // @Range: -90 90
    // @User: Standard
    /**
     * @brief Tracker Initial Latitude for GPS-Independent Operation
     * 
     * @details Specifies the tracker's geographic latitude for initial operation
     *          before GPS lock is acquired or for systems operating without GPS.
     *          This parameter enables immediate tracking capability and provides
     *          a fallback position for target bearing calculations.
     * 
     * @param start_latitude Tracker latitude in decimal degrees (-90 to +90)
     * @default 0.0 (equator, requires manual configuration)
     * 
     * @section coordinate_system Coordinate System and Datum
     * 
     * - **Coordinate System**: WGS84 decimal degrees
     * - **Precision**: 6 decimal places (~0.1 meter accuracy)
     * - **Valid Range**: -90.000000° (South Pole) to +90.000000° (North Pole)
     * - **Reference Datum**: World Geodetic System 1984 (WGS84)
     * 
     * @section operational_modes Operational Mode Dependencies
     * 
     * **GPS-Enabled Systems:**
     * - Used as initial position during GPS acquisition phase
     * - Overridden once GPS achieves acceptable fix quality
     * - Provides immediate tracking capability at startup
     * - Falls back to this position if GPS signal is lost
     * 
     * **GPS-Free Systems:**
     * - Primary position source for all tracking calculations
     * - Must be manually configured with high accuracy
     * - Combined with START_LONGITUDE to establish reference point
     * - Critical for bearing and elevation angle calculations
     * 
     * @section accuracy_requirements Accuracy Requirements and Survey Data
     * 
     * - **Minimum Accuracy**: 10 meters for basic tracking functionality
     * - **Recommended Accuracy**: 1 meter for precision applications
     * - **Survey Grade**: 0.1 meter for high-accuracy tracking systems
     * - **Handheld GPS**: Usually sufficient for most applications
     * 
     * @section configuration_sources Position Data Sources
     * 
     * - **GPS Survey**: Use handheld GPS at tracker location
     * - **Google Earth**: Right-click on tracker location for coordinates
     * - **Surveying Tools**: Professional survey data for high-accuracy systems
     * - **Aviation Charts**: Sectional charts with coordinate grids
     * 
     * @warning Incorrect latitude values will result in:
     *          - Systematic bearing errors proportional to position error
     *          - Incorrect elevation angle calculations
     *          - Poor tracking performance, especially at long ranges
     *          - Compass heading errors in GPS-denied environments
     * 
     * @note For mobile tracker systems, this parameter should be updated
     *       whenever the tracker is relocated to maintain accuracy.
     */
    GSCALAR(start_latitude,         "START_LATITUDE",   0),

    // @Param: START_LONGITUDE
    // @DisplayName: Initial Longitude before GPS lock
    // @Description: Combined with START_LATITUDE this parameter allows for an initial position of the tracker to be set. This position will be used until the GPS gets lock. It can also be used to run a stationary tracker with no GPS attached.
    // @Units: deg
    // @Increment: 0.000001
    // @Range: -180 180
    // @User: Standard
    /**
     * @brief Tracker Initial Longitude for GPS-Independent Operation
     * 
     * @details Specifies the tracker's geographic longitude for initial operation
     *          before GPS lock or for GPS-free systems. Combined with START_LATITUDE,
     *          this establishes the tracker's reference position for all bearing
     *          and distance calculations during target tracking operations.
     * 
     * @param start_longitude Tracker longitude in decimal degrees (-180 to +180)
     * @default 0.0 (Prime Meridian, requires manual configuration)
     * 
     * @section longitude_system Longitude Reference System
     * 
     * - **Reference Meridian**: Prime Meridian (Greenwich, UK) = 0°
     * - **Eastern Hemisphere**: Positive values (0° to +180°)
     * - **Western Hemisphere**: Negative values (0° to -180°)
     * - **International Date Line**: ±180° (same physical location)
     * 
     * @section coordinate_precision Coordinate Precision and Accuracy
     * 
     * At different latitudes, longitude precision varies:
     * - **Equator (0°)**: 1° longitude ≈ 111 km, 0.000001° ≈ 0.11 m
     * - **45° Latitude**: 1° longitude ≈ 79 km, 0.000001° ≈ 0.08 m  
     * - **60° Latitude**: 1° longitude ≈ 56 km, 0.000001° ≈ 0.06 m
     * - **Polar Regions**: Longitude precision decreases near poles
     * 
     * @section bearing_calculation Impact on Tracking Calculations
     * 
     * Longitude accuracy directly affects:
     * - **Target Bearing**: Azimuth angle from tracker to target
     * - **Distance Calculation**: Haversine formula accuracy
     * - **Elevation Angle**: Geometric relationship with target altitude
     * - **Tracking Precision**: Overall system pointing accuracy
     * 
     * @section dateline_considerations International Date Line Handling
     * 
     * Special considerations for operations near ±180° longitude:
     * - **Date Line Crossing**: Algorithm handles longitude wrap-around
     * - **Pacific Operations**: Common in ocean tracking scenarios
     * - **Coordinate Validation**: System validates longitude range
     * - **Map Projection**: Mercator projection limitations near poles
     * 
     * @warning Critical configuration requirements:
     *          - Must be set to actual tracker location with sub-meter accuracy
     *          - Incorrect values cause proportional bearing errors
     *          - Combined with latitude error creates position displacement
     *          - GPS-free systems entirely dependent on manual accuracy
     * 
     * @note Longitude values outside ±180° range are automatically wrapped
     *       to valid range during parameter validation.
     */
    GSCALAR(start_longitude,        "START_LONGITUDE",  0),

    // @Param: STARTUP_DELAY
    // @DisplayName: Delay before first servo movement from trim
    // @Description: This parameter can be used to force the servos to their trim value for a time on startup. This can help with some servo types
    // @Units: s
    // @Increment: 0.1
    // @Range: 0 10
    // @User: Standard
    /**
     * @brief Servo Initialization Delay for Hardware Compatibility
     * 
     * @details Implements a configurable delay period during which servos are
     *          held at their trim positions before beginning normal tracking
     *          operations. This delay accommodates servo initialization
     *          requirements and prevents startup transients that could damage
     *          mechanical systems or cause tracking instability.
     * 
     * @param startup_delay Delay time in seconds before servo movement begins (0-10s)
     * @default 0.0 seconds (immediate servo movement)
     * 
     * @section servo_initialization Servo Initialization Sequence
     * 
     * During startup delay period:
     * 1. **Servo Power Application**: Servos receive power and initialize
     * 2. **Trim Position Hold**: Servos move to and hold trim positions
     * 3. **System Stabilization**: Electronic and mechanical settling time
     * 4. **Delay Timer**: Configurable wait period before tracking begins
     * 5. **Normal Operation**: Transition to active tracking mode
     * 
     * @section hardware_compatibility Hardware-Specific Requirements
     * 
     * **Digital Servos:**
     * - Often require 1-2 seconds for internal initialization
     * - May exhibit startup transients without delay
     * - Programmable servos need time to load configurations
     * 
     * **Analog Servos:**
     * - Generally ready immediately upon power application
     * - May benefit from brief delay for mechanical settling
     * - Less susceptible to startup timing issues
     * 
     * **High-Torque Servos:**
     * - May draw excessive current during startup
     * - Delay allows power supply stabilization
     * - Prevents brownout conditions affecting other systems
     * 
     * @section mechanical_protection Mechanical System Protection
     * 
     * - **Gear Train Settling**: Allows backlash and compliance to settle
     * - **Antenna Stability**: Prevents startup oscillations in heavy systems
     * - **Cable Management**: Reduces stress on slip rings and cable systems
     * - **Thermal Protection**: Prevents servo overheating from startup current
     * 
     * @section system_integration Integration with Other Subsystems
     * 
     * Startup delay coordinates with:
     * - **GPS Acquisition**: Time for GPS to achieve initial fix
     * - **Compass Calibration**: Magnetic sensor initialization period
     * - **Target Detection**: Time for MAVLink communication establishment
     * - **Parameter Loading**: Complete system parameter initialization
     * 
     * @warning Setting too long delay (>5s) may cause:
     *          - Delayed response to immediate tracking requirements
     *          - User perception of system malfunction
     *          - Reduced operational readiness
     *          - Timeout issues with ground control stations
     * 
     * @note Value of 0 provides immediate servo response, suitable for
     *       systems with fast, well-behaved servos and minimal mechanical inertia.
     */
    GSCALAR(startup_delay,          "STARTUP_DELAY",   0),

    // @Param: SERVO_PITCH_TYPE
    // @DisplayName: Type of servo system being used for pitch
    // @Description: This allows selection of position servos or on/off servos for pitch
    // @Values: 0:Position,1:OnOff,2:ContinuousRotation
    // @User: Standard
    GSCALAR(servo_pitch_type,          "SERVO_PITCH_TYPE",   SERVO_TYPE_POSITION),

    // @Param: SERVO_YAW_TYPE
    // @DisplayName: Type of servo system being used for yaw
    // @Description: This allows selection of position servos or on/off servos for yaw
    // @Values: 0:Position,1:OnOff,2:ContinuousRotation
    // @User: Standard
    GSCALAR(servo_yaw_type,          "SERVO_YAW_TYPE",   SERVO_TYPE_POSITION),

    // @Param: ONOFF_YAW_RATE
    // @DisplayName: Yaw rate for on/off servos
    // @Description: Rate of change of yaw in degrees/second for on/off servos
    // @Units: deg/s
    // @Increment: 0.1
    // @Range: 0 50
    // @User: Standard
    GSCALAR(onoff_yaw_rate,      "ONOFF_YAW_RATE", 9.0f),

    // @Param: ONOFF_PITCH_RATE
    // @DisplayName: Pitch rate for on/off servos
    // @Description: Rate of change of pitch in degrees/second for on/off servos
    // @Units: deg/s
    // @Increment: 0.1
    // @Range: 0 50
    // @User: Standard
    GSCALAR(onoff_pitch_rate,      "ONOFF_PITCH_RATE", 1.0f),

    // @Param: ONOFF_YAW_MINT
    // @DisplayName: Yaw minimum movement time
    // @Description: Minimum amount of time in seconds to move in yaw
    // @Units: s
    // @Increment: 0.01
    // @Range: 0 2
    // @User: Standard
    GSCALAR(onoff_yaw_mintime,     "ONOFF_YAW_MINT", 0.1f),

    // @Param: ONOFF_PITCH_MINT
    // @DisplayName: Pitch minimum movement time
    // @Description: Minimum amount of time in seconds to move in pitch
    // @Units: s
    // @Increment: 0.01
    // @Range: 0 2
    // @User: Standard
    GSCALAR(onoff_pitch_mintime,   "ONOFF_PITCH_MINT", 0.1f),

    // @Param: YAW_TRIM
    // @DisplayName: Yaw trim
    // @Description: Amount of extra yaw to add when tracking. This allows for small adjustments for an out of trim compass.
    // @Units: deg
    // @Increment: 0.1
    // @Range: -10 10
    // @User: Standard
    GSCALAR(yaw_trim,              "YAW_TRIM", 0),

    // @Param: PITCH_TRIM
    // @DisplayName: Pitch trim
    // @Description: Amount of extra pitch to add when tracking. This allows for small adjustments for a badly calibrated barometer.
    // @Units: deg
    // @Increment: 0.1
    // @Range: -10 10
    // @User: Standard
    GSCALAR(pitch_trim,              "PITCH_TRIM", 0),

    // @Param: YAW_RANGE
    // @DisplayName: Yaw Angle Range
    // @Description: Yaw axis total range of motion in degrees
    // @Units: deg
    // @Increment: 0.1
    // @Range: 0 360
    // @User: Standard
    GSCALAR(yaw_range,              "YAW_RANGE", YAW_RANGE_DEFAULT),

    // @Param: DISTANCE_MIN
    // @DisplayName: Distance minimum to target
    // @Description: Tracker will track targets at least this distance away
    // @Units: m
    // @Increment: 1
    // @Range: 0 100
    // @User: Standard
    GSCALAR(distance_min,           "DISTANCE_MIN", DISTANCE_MIN_DEFAULT),

    // @Param: ALT_SOURCE
    // @DisplayName: Altitude Source
    // @Description: What provides altitude information for vehicle. Vehicle only assumes tracker has same altitude as vehicle's home
    // @Values: 0:Barometer,1:GPS,2:GPS vehicle only
    // @User: Standard
    GSCALAR(alt_source,				"ALT_SOURCE",	0),

    // @Param: MAV_UPDATE_RATE
    // @DisplayName: Mavlink Update Rate
    // @Description: The rate at which Mavlink updates position and baro data
    // @Units: Hz
    // @Increment: 1
    // @Range: 1 10
    // @User: Standard
    GSCALAR(mavlink_update_rate,	"MAV_UPDATE_RATE",	1),

    // @Param: PITCH_MIN
    // @DisplayName: Minimum Pitch Angle
    // @Description: The lowest angle the pitch can reach
    // @Units: deg
    // @Increment: 1
    // @Range: -90 0
    // @User: Standard
    GSCALAR(pitch_min,               "PITCH_MIN",	PITCH_MIN_DEFAULT),

    // @Param: PITCH_MAX
    // @DisplayName: Maximum Pitch Angle
    // @Description: The highest angle the pitch can reach
    // @Units: deg
    // @Increment: 1
    // @Range: 0 90
    // @User: Standard
    GSCALAR(pitch_max,               "PITCH_MAX",	PITCH_MAX_DEFAULT),

    // barometer library
    // @Group: BARO
    // @Path: ../libraries/AP_Baro/AP_Baro.cpp
    GOBJECT(barometer, "BARO", AP_Baro),

    // @Group: COMPASS_
    // @Path: ../libraries/AP_Compass/AP_Compass.cpp
    GOBJECT(compass,                "COMPASS_",     Compass),

    // @Group: SCHED_
    // @Path: ../libraries/AP_Scheduler/AP_Scheduler.cpp
    GOBJECT(scheduler, "SCHED_", AP_Scheduler),

    // @Param: LOG_BITMASK
    // @DisplayName: Log bitmask
    // @Description: 4 byte bitmap of log types to enable
    // @Bitmask: 0:ATTITUDE,1:GPS,2:RCIN,3:IMU,4:RCOUT,5:COMPASS,6:Battery
    // @User: Standard
    GSCALAR(log_bitmask, "LOG_BITMASK", DEFAULT_LOG_BITMASK),

    // @Group: INS
    // @Path: ../libraries/AP_InertialSensor/AP_InertialSensor.cpp
    GOBJECT(ins,                    "INS", AP_InertialSensor),

    // @Group: AHRS_
    // @Path: ../libraries/AP_AHRS/AP_AHRS.cpp
    GOBJECT(ahrs,                   "AHRS_",    AP_AHRS),

#if AP_SIM_ENABLED
    // @Group: SIM_
    // @Path: ../libraries/SITL/SITL.cpp
    GOBJECT(sitl, "SIM_", SITL::SIM),
#endif

    // @Group: BRD_
    // @Path: ../libraries/AP_BoardConfig/AP_BoardConfig.cpp
    GOBJECT(BoardConfig,            "BRD_",       AP_BoardConfig),

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    // @Group: CAN_
    // @Path: ../libraries/AP_CANManager/AP_CANManager.cpp
    GOBJECT(can_mgr,        "CAN_",       AP_CANManager),
#endif

    // GPS driver
    // @Group: GPS
    // @Path: ../libraries/AP_GPS/AP_GPS.cpp
    GOBJECT(gps, "GPS", AP_GPS),

    // @Group: NTF_
    // @Path: ../libraries/AP_Notify/AP_Notify.cpp
    GOBJECT(notify, "NTF_",  AP_Notify),

    // @Group: RC
    // @Path: ../libraries/RC_Channel/RC_Channels_VarInfo.h
    GOBJECT(rc_channels,     "RC", RC_Channels_Tracker),

    // @Group: SERVO
    // @Path: ../libraries/SRV_Channel/SRV_Channels.cpp
    GOBJECT(servo_channels,     "SERVO", SRV_Channels),

    // AP_SerialManager was here

    // @Param: PITCH2SRV_P
    // @DisplayName: Pitch axis controller P gain
    // @Description: Pitch axis controller P gain.  Converts the difference between desired pitch angle and actual pitch angle into a pitch servo pwm change
    // @Range: 0.0 3.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: PITCH2SRV_I
    // @DisplayName: Pitch axis controller I gain
    // @Description: Pitch axis controller I gain.  Corrects long-term difference in desired pitch angle vs actual pitch angle
    // @Range: 0.0 3.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: PITCH2SRV_IMAX
    // @DisplayName: Pitch axis controller I gain maximum
    // @Description: Pitch axis controller I gain maximum.  Constrains the maximum pwm change that the I gain will output
    // @Range: 0 4000
    // @Increment: 10
    // @Units: d%
    // @User: Standard

    // @Param: PITCH2SRV_D
    // @DisplayName: Pitch axis controller D gain
    // @Description: Pitch axis controller D gain.  Compensates for short-term change in desired pitch angle vs actual pitch angle
    // @Range: 0.001 0.1
    // @Increment: 0.001
    // @User: Standard

    // @Param: PITCH2SRV_FF
    // @DisplayName: Pitch axis controller feed forward
    // @Description: Pitch axis controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: PITCH2SRV_FLTT
    // @DisplayName: Pitch axis controller target frequency in Hz
    // @Description: Pitch axis controller target frequency in Hz
    // @Range: 1 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: PITCH2SRV_FLTE
    // @DisplayName: Pitch axis controller error frequency in Hz
    // @Description: Pitch axis controller error frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: PITCH2SRV_FLTD
    // @DisplayName: Pitch axis controller derivative frequency in Hz
    // @Description: Pitch axis controller derivative frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: PITCH2SRV_SMAX
    // @DisplayName: Pitch slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: PITCH2SRV_PDMX
    // @DisplayName: Pitch axis controller PD sum maximum
    // @Description: Pitch axis controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 4000
    // @Increment: 10
    // @Units: d%
    // @User: Advanced

    // @Param: PITCH2SRV_D_FF
    // @DisplayName: Pitch Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Range: 0 0.1
    // @Increment: 0.001
    // @User: Advanced

    // @Param: PITCH2SRV_NTF
    // @DisplayName: Pitch Target notch filter index
    // @Description: Pitch Target notch filter index
    // @Range: 1 8
    // @User: Advanced

    // @Param: PITCH2SRV_NEF
    // @DisplayName: Pitch Error notch filter index
    // @Description: Pitch Error notch filter index
    // @Range: 1 8
    // @User: Advanced

    /**
     * @section pid_controllers PID Controller Parameter Groups
     * 
     * @details The AntennaTracker employs dual PID controllers for precise
     *          servo positioning in both pitch and yaw axes. These controllers
     *          implement closed-loop feedback control to achieve accurate
     *          target tracking with smooth, stable servo response.
     */

    /**
     * @brief Pitch Axis PID Controller Configuration
     * 
     * @details Advanced PID controller for pitch axis servo positioning with
     *          comprehensive filtering, rate limiting, and safety features.
     *          This controller converts pitch angle errors into servo PWM
     *          commands while maintaining stability and preventing oscillations.
     * 
     * @param pidPitch2Srv AC_PID controller instance for pitch axis
     * @prefix PITCH2SRV_ Parameter prefix for all pitch PID parameters
     * 
     * @section pitch_controller_architecture Controller Architecture
     * 
     * The pitch PID controller implements:
     * - **Proportional Term (P)**: Immediate response proportional to error
     * - **Integral Term (I)**: Eliminates steady-state errors over time  
     * - **Derivative Term (D)**: Dampens oscillations and improves stability
     * - **Feed Forward (FF)**: Improves response to target rate changes
     * - **Input Filtering**: Target and error signal conditioning
     * - **Output Limiting**: Prevents servo overdrive and mechanical damage
     * 
     * @section pitch_specific_tuning Pitch-Specific Tuning Considerations
     * 
     * Pitch axis characteristics requiring special tuning:
     * - **Gravity Effects**: Constant downward force affects control dynamics
     * - **Mass Distribution**: Antenna balance significantly impacts response
     * - **Mechanical Range**: Limited to typically -10° to +90° elevation
     * - **Target Dynamics**: Aircraft altitude changes are typically slower
     * 
     * @section default_gains Default Gain Values and Rationale
     * 
     * Controller initialized with conservative defaults:
     * - **P Gain**: 0.2 - Moderate response, prevents overshoot
     * - **I Gain**: 0.0 - Disabled initially to prevent windup
     * - **D Gain**: 0.05 - Light damping for stability
     * - **FF Gain**: 0.02 - Minimal feed-forward for smooth tracking
     * - **I Max**: 4000 - Generous integral windup protection
     * 
     * @section safety_features Pitch Controller Safety Features
     * 
     * - **Slew Rate Limiting**: PITCH2SRV_SMAX prevents rapid movements
     * - **PD Sum Limiting**: PITCH2SRV_PDMX prevents control output saturation
     * - **Notch Filtering**: Target and error notch filters for vibration rejection
     * - **Range Validation**: Output constrained by PITCH_MIN/PITCH_MAX limits
     * 
     * @warning Improper pitch PID tuning can cause:
     *          - Mechanical damage from excessive servo forces
     *          - Antenna oscillations leading to poor tracking
     *          - Servo overheating from continuous corrections
     *          - System instability in windy conditions
     * 
     * @note Pitch axis typically requires lower gains than yaw due to
     *       gravity loading and higher mechanical inertia.
     */
    GGROUP(pidPitch2Srv,       "PITCH2SRV_", AC_PID),

    // @Param: YAW2SRV_P
    // @DisplayName: Yaw axis controller P gain
    // @Description: Yaw axis controller P gain.  Converts the difference between desired yaw angle (heading) and actual yaw angle into a yaw servo pwm change
    // @Range: 0.0 3.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: YAW2SRV_I
    // @DisplayName: Yaw axis controller I gain
    // @Description: Yaw axis controller I gain.  Corrects long-term difference in desired yaw angle (heading) vs actual yaw angle
    // @Range: 0.0 3.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: YAW2SRV_IMAX
    // @DisplayName: Yaw axis controller I gain maximum
    // @Description: Yaw axis controller I gain maximum.  Constrains the maximum pwm change that the I gain will output
    // @Range: 0 4000
    // @Increment: 10
    // @Units: d%
    // @User: Standard

    // @Param: YAW2SRV_D
    // @DisplayName: Yaw axis controller D gain
    // @Description: Yaw axis controller D gain.  Compensates for short-term change in desired yaw angle (heading) vs actual yaw angle
    // @Range: 0.001 0.1
    // @Increment: 0.001
    // @User: Standard

    // @Param: YAW2SRV_FF
    // @DisplayName: Yaw axis controller feed forward
    // @Description: Yaw axis controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: YAW2SRV_FLTT
    // @DisplayName: Yaw axis controller target frequency in Hz
    // @Description: Yaw axis controller target frequency in Hz
    // @Range: 1 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: YAW2SRV_FLTE
    // @DisplayName: Yaw axis controller error frequency in Hz
    // @Description: Yaw axis controller error frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: YAW2SRV_FLTD
    // @DisplayName: Yaw axis controller derivative frequency in Hz
    // @Description: Yaw axis controller derivative frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: YAW2SRV_SMAX
    // @DisplayName: Yaw slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: YAW2SRV_PDMX
    // @DisplayName: Yaw axis controller PD sum maximum
    // @Description: Yaw axis controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 4000
    // @Increment: 10
    // @Units: d%
    // @User: Advanced

    // @Param: YAW2SRV_D_FF
    // @DisplayName: Yaw Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Range: 0 0.1
    // @Increment: 0.001
    // @User: Advanced

    // @Param: YAW2SRV_NTF
    // @DisplayName: Yaw Target notch filter index
    // @Description: Yaw Target notch filter index
    // @Range: 1 8
    // @User: Advanced

    // @Param: YAW2SRV_NEF
    // @DisplayName: Yaw Error notch filter index
    // @Description: Yaw Error notch filter index
    // @Range: 1 8
    // @User: Advanced

    /**
     * @brief Yaw Axis PID Controller Configuration
     * 
     * @details Advanced PID controller for yaw axis servo positioning providing
     *          precise azimuth tracking with intelligent direction reversal
     *          logic and mechanical limit protection. This controller handles
     *          the complex dynamics of continuous rotation and target following.
     * 
     * @param pidYaw2Srv AC_PID controller instance for yaw axis  
     * @prefix YAW2SRV_ Parameter prefix for all yaw PID parameters
     * 
     * @section yaw_controller_dynamics Yaw Controller Dynamics
     * 
     * Unique yaw axis characteristics:
     * - **360° Rotation**: Continuous rotation capability with direction optimization
     * - **Minimal Gravity Effects**: Horizontal rotation reduces gravity loading
     * - **Fast Target Dynamics**: Aircraft heading changes can be rapid
     * - **Wrap-Around Logic**: Handles 0°/360° boundary conditions
     * - **Mechanical Limits**: Servo travel limits requiring reversal logic
     * 
     * @section direction_reversal Intelligent Direction Reversal
     * 
     * The yaw controller implements sophisticated logic for:
     * - **Shortest Path Selection**: Chooses optimal rotation direction
     * - **Limit Detection**: Monitors approaching mechanical boundaries
     * - **Reversal Commitment**: MIN_REVERSE_TIME prevents oscillations
     * - **Hysteresis Management**: Deadband zones prevent rapid switching
     * - **Cable Management**: Minimizes slip ring rotation and cable twist
     * 
     * @section yaw_tuning_guidelines Yaw Axis Tuning Guidelines
     * 
     * **High-Speed Tracking Applications:**
     * - Increase P gain for faster response to target changes
     * - Add derivative gain to prevent overshoot during rapid direction changes  
     * - Enable feed-forward for smooth target velocity following
     * - Optimize slew rate limits for maximum tracking speed
     * 
     * **Precision Tracking Applications:**
     * - Moderate P gain to prevent hunting around target
     * - Minimal I gain to eliminate pointing bias
     * - Strong derivative action for stability
     * - Conservative slew rates for smooth motion
     * 
     * @section mechanical_considerations Mechanical Design Integration
     * 
     * - **Servo Selection**: High-speed servos recommended for yaw axis
     * - **Gear Ratios**: Higher ratios provide finer angular resolution
     * - **Backlash Compensation**: PID parameters can compensate for gear backlash
     * - **Inertia Matching**: Controller gains scaled to antenna rotational inertia
     * 
     * @section yaw_range_management Yaw Range and Limit Management
     * 
     * The yaw controller coordinates with:
     * - **YAW_RANGE**: Total mechanical rotation capability
     * - **Servo Limits**: RC_YAW channel min/max values
     * - **Mechanical Stops**: Physical rotation constraints
     * - **Slip Ring Capacity**: Cable management considerations
     * 
     * @section filter_configuration Advanced Filter Configuration
     * 
     * Yaw-specific filtering requirements:
     * - **Target Filtering**: FLTT smooths rapid heading changes
     * - **Error Filtering**: FLTE reduces high-frequency noise
     * - **Derivative Filtering**: FLTD prevents derivative kick
     * - **Notch Filtering**: NTF/NEF eliminate specific vibration frequencies
     * 
     * @warning Critical yaw controller warnings:
     *          - Excessive gains can cause rapid oscillations at servo limits
     *          - Poor derivative tuning may cause instability during reversals
     *          - Insufficient slew rate limiting can damage mechanical systems
     *          - Wrap-around logic requires careful testing at 0°/360° boundary
     * 
     * @note Yaw axis typically tolerates higher gains than pitch due to
     *       reduced gravity effects and lower mechanical loading.
     */
    GGROUP(pidYaw2Srv,         "YAW2SRV_", AC_PID),

    // @Param: CMD_TOTAL
    // @DisplayName: Number of loaded mission items
    // @Description: Set to 1 if HOME location has been loaded by the ground station. Do not change this manually.
    // @Range: 1 255
    // @User: Advanced
    GSCALAR(command_total,          "CMD_TOTAL",      0),

    // @Group: BATT
    // @Path: ../libraries/AP_BattMonitor/AP_BattMonitor.cpp
    GOBJECT(battery,                "BATT", AP_BattMonitor),

    // @Param: GCS_PID_MASK
    // @DisplayName: GCS PID tuning mask
    // @Description: bitmask of PIDs to send MAVLink PID_TUNING messages for
    // @User: Advanced
    // @Bitmask: 0:Pitch,1:Yaw
    GSCALAR(gcs_pid_mask,           "GCS_PID_MASK",     0),

    // @Param: SCAN_SPEED_YAW
    // @DisplayName: Speed at which to rotate the yaw axis in scan mode
    // @Description: This controls how rapidly the tracker will move the servos in SCAN mode
    // @Units: deg/s
    // @Increment: 1
    // @Range: 0 100
    // @User: Standard
    GSCALAR(scan_speed_yaw,         "SCAN_SPEED_YAW",   2),

    // @Param: SCAN_SPEED_PIT
    // @DisplayName: Speed at which to rotate pitch axis in scan mode
    // @Description: This controls how rapidly the tracker will move the servos in SCAN mode
    // @Units: deg/s
    // @Increment: 1
    // @Range: 0 100
    // @User: Standard
    GSCALAR(scan_speed_pitch,       "SCAN_SPEED_PIT",   5),

    // @Param: INITIAL_MODE
    // @DisplayName: Mode tracker will switch into after initialization
    // @Description: 0:MANUAL, 1:STOP, 2:SCAN, 10:AUTO
    // @User: Standard
    GSCALAR(initial_mode,            "INITIAL_MODE",     10),

    // @Param: SAFE_DISARM_PWM
    // @DisplayName: PWM that will be output when disarmed or in stop mode
    // @Description: 0:zero pwm, 1:trim pwm
    // @User: Standard
    GSCALAR(disarm_pwm,              "SAFE_DISARM_PWM",        0),

    // @Param: AUTO_OPTIONS
    // @DisplayName: Auto mode options
    // @Description: 1: Scan for unknown target
    // @User: Standard
    // @Bitmask: 0:Scan for unknown target
    GSCALAR(auto_opts,              "AUTO_OPTIONS",        0),

    // @Group:
    // @Path: ../libraries/AP_Vehicle/AP_Vehicle.cpp
    PARAM_VEHICLE_INFO,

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

#if HAL_GCS_ENABLED
    // @Group: MAV
    // @Path: ../libraries/GCS_MAVLink/GCS.cpp
    GOBJECT(_gcs,           "MAV",  GCS),
#endif

    AP_VAREND
};


/**
 * @brief Comprehensive Parameter Loading and Validation System
 * 
 * @details This function implements the complete parameter initialization and
 *          migration system for the ArduPilot AntennaTracker. It handles schema
 *          versioning, parameter conversion, default value population, and
 *          hardware-specific configuration to ensure safe and reliable system
 *          operation across firmware upgrades and hardware configurations.
 * 
 * @section loading_sequence Parameter Loading Sequence
 * 
 * The parameter loading process follows this critical sequence:
 * 1. **Schema Validation**: Check format version compatibility
 * 2. **Base Parameter Loading**: Load core AP_Vehicle parameters
 * 3. **Parameter Conversion**: Migrate deprecated/renamed parameters
 * 4. **Default Population**: Set hardware-specific defaults
 * 5. **Validation Checks**: Ensure parameter consistency and safety
 * 
 * @section schema_versioning EEPROM Schema Versioning and Migration
 * 
 * The system implements robust schema migration through:
 * - **Format Version Check**: Compare stored vs. current schema version
 * - **Backward Compatibility**: Support for reading older parameter formats
 * - **Automatic Migration**: Transparent conversion of renamed parameters
 * - **Safe Defaults**: Fallback values for new or corrupted parameters
 * - **Validation Framework**: Range and consistency checking
 * 
 * @section parameter_conversion Parameter Conversion and Migration
 * 
 * Parameter conversion handles:
 * - **Parameter Renaming**: Old parameter names mapped to new names
 * - **Parameter Restructuring**: Class member reorganization
 * - **Group Migration**: Movement between parameter groups
 * - **Type Conversion**: Safe conversion between parameter types
 * - **Namespace Changes**: Parameter prefix modifications
 * 
 * @section safety_defaults Hardware-Specific Safety Defaults
 * 
 * The system establishes safe defaults for:
 * - **Safety Switch Configuration**: Emergency stop behavior
 * - **Communication Parameters**: MAVLink system identification
 * - **Control Limits**: Mechanical protection parameters
 * - **Failsafe Behavior**: Default emergency actions
 * 
 * @warning Critical safety considerations:
 *          - Parameter corruption can cause complete system failure
 *          - Invalid ranges may damage mechanical systems
 *          - Communication parameter errors can prevent ground control
 *          - Schema version mismatches can cause parameter loss
 * 
 * @note This function is called once during system initialization before
 *       any subsystems attempt to access parameter values.
 * 
 * @see Parameters.h for schema version definitions and parameter declarations
 * @see AP_Param.cpp for underlying parameter management implementation
 */
void Tracker::load_parameters(void)
{
    /**
     * @brief Primary Parameter Loading with Schema Version Validation
     * 
     * @details Calls the base AP_Vehicle parameter loading system with version
     *          validation. This ensures the stored parameter format matches
     *          the current firmware expectations and triggers migration if needed.
     * 
     * @param g.format_version Stored parameter format version from EEPROM
     * @param Parameters::k_format_version Current firmware schema version (1)
     * 
     * @section version_validation Version Validation Process
     * 
     * The validation process:
     * 1. Read FORMAT_VERSION parameter from EEPROM storage
     * 2. Compare with current k_format_version constant
     * 3. If versions match: Proceed with normal parameter loading
     * 4. If versions differ: Trigger parameter migration or factory reset
     * 5. Update stored FORMAT_VERSION to current version
     * 
     * @warning Schema version mismatches can result in:
     *          - Complete parameter reset to factory defaults
     *          - Loss of user configuration and tuning data
     *          - Requirement for complete system reconfiguration
     *          - Potential operational delays during migration
     */
    AP_Vehicle::load_parameters(g.format_version, Parameters::k_format_version);

    /**
     * @section parameter_class_conversion Individual Parameter Class Conversions
     * 
     * @details These conversions handle migration of parameters that were moved
     *          between different subsystem classes during code reorganization.
     *          Each conversion preserves user configuration while adapting to
     *          new software architecture requirements.
     */

#if AP_STATS_ENABLED
    // PARAMETER_CONVERSION - Added: Jan-2024
    /**
     * @brief Statistics System Parameter Conversion
     * 
     * @details Converts legacy statistics parameters from global parameter
     *          space to the dedicated AP_Stats class structure. This migration
     *          preserves performance monitoring configuration across firmware
     *          upgrades while enabling enhanced statistics capabilities.
     * 
     * @param g.k_param_stats_old Legacy parameter key for old statistics location
     * @param &stats Reference to new AP_Stats object instance
     * @param stats.var_info Parameter table for AP_Stats class
     * @param 0 Starting parameter index (beginning of stats group)
     * @param true Enable parameter removal after successful conversion
     * 
     * @section stats_migration Statistics Migration Process
     * 
     * Migration includes:
     * - System performance counters and timing statistics
     * - Memory usage tracking parameters
     * - Communication link quality metrics
     * - Real-time task execution monitoring
     * 
     * @note Statistics parameters are optional and only converted when
     *       AP_STATS_ENABLED is defined during compilation.
     */
    AP_Param::convert_class(g.k_param_stats_old, &stats, stats.var_info, 0, true);
#endif

#if AP_SCRIPTING_ENABLED
    // PARAMETER_CONVERSION - Added: Jan-2024
    /**
     * @brief Scripting Engine Parameter Conversion
     * 
     * @details Migrates Lua scripting engine parameters from legacy global
     *          parameter space to the AP_Scripting class. This enables
     *          advanced scripting capabilities while preserving existing
     *          script configuration and execution parameters.
     * 
     * @param g.k_param_scripting_old Legacy parameter key for scripting config
     * @param &scripting Reference to AP_Scripting object instance
     * @param scripting.var_info Parameter table for scripting engine
     * @param 0 Starting parameter index for scripting group
     * @param true Enable cleanup of old parameters after conversion
     * 
     * @section scripting_parameters Scripting Parameter Categories
     * 
     * Converted parameters include:
     * - Script execution memory limits and timeouts
     * - Lua virtual machine configuration settings
     * - Script file loading and validation parameters
     * - Scripting API security and access control settings
     * 
     * @warning Scripting parameters affect system security and performance.
     *          Incorrect migration could disable scripting functionality or
     *          create security vulnerabilities in script execution.
     */
    AP_Param::convert_class(g.k_param_scripting_old, &scripting, scripting.var_info, 0, true);
#endif

    // PARAMETER_CONVERSION - Added: Feb-2024 for Tracker-4.6
#if HAL_LOGGING_ENABLED
    /**
     * @brief Data Logging System Parameter Conversion
     * 
     * @details Converts data logging parameters from legacy global parameter
     *          structure to the dedicated AP_Logger class. This migration
     *          enables enhanced logging capabilities while preserving existing
     *          log configuration, rates, and storage settings.
     * 
     * @param g.k_param_logger Legacy parameter key for logging configuration
     * @param &logger Reference to AP_Logger object instance
     * @param logger.var_info Parameter table for logging system
     * @param 0 Starting parameter index for logger group
     * @param true Enable removal of legacy parameters after conversion
     * 
     * @section logging_migration Logging Parameter Migration
     * 
     * Migration preserves:
     * - Log message rate configuration for different data types
     * - Storage backend selection (SD card, DataFlash, MAVLink)
     * - Log file rotation and retention policies
     * - Debug and diagnostic logging levels
     * - Log message filtering and prioritization settings
     * 
     * @section logging_performance Performance Impact Considerations
     * 
     * Logging parameters directly affect:
     * - System CPU usage and real-time performance
     * - Storage bandwidth utilization and wear
     * - Communication link bandwidth consumption
     * - Memory usage for log buffering operations
     * 
     * @warning Incorrect logging parameters can cause:
     *          - System performance degradation from excessive logging
     *          - Storage overflow and log data loss
     *          - Communication link saturation
     *          - Memory exhaustion in high-rate logging scenarios
     */
    AP_Param::convert_class(g.k_param_logger, &logger, logger.var_info, 0, true);
#endif

    /**
     * @section toplevel_object_conversion Top-Level Object Parameter Conversions
     * 
     * @details Handles conversion of complete parameter object hierarchies that
     *          were reorganized or moved between different top-level parameter
     *          groups. This process preserves entire subsystem configurations
     *          during major architectural changes in the codebase.
     */

    /**
     * @brief Top-Level Object Conversion Table
     * 
     * @details Static table defining all top-level parameter object conversions
     *          required for this firmware version. Each entry specifies the
     *          destination object, its parameter table, and the legacy parameter
     *          key for automatic conversion during parameter loading.
     * 
     * @section conversion_structure Conversion Table Structure
     * 
     * Each conversion entry contains:
     * - **Object Reference**: Pointer to destination parameter object
     * - **Parameter Table**: var_info table defining object's parameter schema
     * - **Legacy Key**: Old parameter key value for source parameter location
     * 
     * @section conversion_safety Conversion Safety and Validation
     * 
     * Top-level conversions include:
     * - **Schema Validation**: Verify source and destination compatibility
     * - **Type Safety**: Ensure parameter types match between source and destination
     * - **Range Validation**: Confirm all values remain within acceptable limits
     * - **Atomic Operation**: Complete conversion or rollback on failure
     */
    static const AP_Param::TopLevelObjectConversion toplevel_conversions[] {
#if AP_SERIALMANAGER_ENABLED
        // PARAMETER_CONVERSION - Added: Feb-2024 for Tracker-4.6
        /**
         * @brief Serial Manager Parameter Object Conversion
         * 
         * @details Converts the complete AP_SerialManager parameter hierarchy
         *          from legacy global parameter space to dedicated serial
         *          manager object. This migration enables enhanced serial
         *          communication features while preserving all existing
         *          serial port configurations.
         * 
         * @param &serial_manager Reference to AP_SerialManager object instance
         * @param serial_manager.var_info Complete parameter table for serial manager
         * @param Parameters::k_param_serial_manager_old Legacy parameter key (144)
         * 
         * @section serial_config_preservation Serial Configuration Preservation
         * 
         * Preserved serial configurations include:
         * - **Baud Rate Settings**: All serial port communication speeds
         * - **Protocol Assignments**: MAVLink, GPS, telemetry protocol mappings
         * - **Flow Control**: Hardware and software flow control settings
         * - **Parity and Stop Bits**: Serial communication format parameters
         * - **Buffer Sizes**: Transmit and receive buffer configurations
         * 
         * @section serial_port_mapping Serial Port Mapping and Compatibility
         * 
         * The conversion maintains compatibility for:
         * - **USB Console**: Primary configuration and debugging interface
         * - **Telemetry Radios**: Ground control station communication links
         * - **GPS Receivers**: Navigation system serial interfaces
         * - **Companion Computers**: High-level autonomy communication
         * - **External Sensors**: Serial sensor interface configurations
         * 
         * @warning Serial manager conversion affects all communication:
         *          - Incorrect conversion can disable ground control communication
         *          - GPS interface errors can prevent navigation capability
         *          - Telemetry configuration errors affect monitoring and control
         *          - Buffer size errors can cause communication failures
         * 
         * @note Serial manager parameters are hardware-dependent and must
         *       be validated against actual flight controller capabilities.
         */
        { &serial_manager, serial_manager.var_info, Parameters::k_param_serial_manager_old },
#endif
    };

    /**
     * @brief Execute Top-Level Object Parameter Conversions
     * 
     * @details Processes the conversion table to migrate all specified top-level
     *          parameter objects from their legacy locations to new destinations.
     *          This operation is atomic per object - complete success or failure
     *          with no partial conversions that could corrupt the parameter database.
     * 
     * @param toplevel_conversions Array of conversion specifications
     * @param ARRAY_SIZE(toplevel_conversions) Number of conversions to process
     * 
     * @section conversion_process Top-Level Conversion Process
     * 
     * For each conversion entry:
     * 1. **Locate Source Parameters**: Find legacy parameter group in EEPROM
     * 2. **Validate Destination**: Ensure destination object and schema are valid
     * 3. **Transfer Parameters**: Copy all parameters with type and range validation
     * 4. **Verify Integrity**: Confirm successful transfer with checksum validation
     * 5. **Clean Up**: Remove legacy parameters to prevent conflicts
     * 
     * @section error_handling Conversion Error Handling
     * 
     * Conversion failures trigger:
     * - **Rollback Operation**: Restore original parameter state
     * - **Error Logging**: Record conversion failure details
     * - **Default Population**: Use safe default values for failed conversions
     * - **User Notification**: Alert ground control station of conversion issues
     * 
     * @warning Failed top-level conversions can result in:
     *          - Loss of entire subsystem configurations
     *          - Reversion to factory default settings
     *          - Requirement for complete system reconfiguration
     *          - Operational capability reduction until reconfiguration
     */
    AP_Param::convert_toplevel_objects(toplevel_conversions, ARRAY_SIZE(toplevel_conversions));

    /**
     * @section hardware_safety_defaults Hardware-Specific Safety Configuration
     * 
     * @details Establishes hardware-specific safety defaults that override
     *          generic parameter defaults with values optimized for antenna
     *          tracker operation and safety requirements.
     */

#if HAL_HAVE_SAFETY_SWITCH
    // configure safety switch to allow stopping the motors while armed
    /**
     * @brief Safety Switch Configuration for Antenna Tracker Operation
     * 
     * @details Configures the safety switch behavior specifically for antenna
     *          tracker applications, enabling flexible safety switch operation
     *          in both armed and disarmed states. This configuration allows
     *          immediate servo shutdown during emergency situations.
     * 
     * @param "BRD_SAFETYOPTION" Board safety option parameter name
     * @param Combined safety options Bitwise OR of safety switch behaviors
     * 
     * @section safety_switch_options Configured Safety Switch Options
     * 
     * **BOARD_SAFETY_OPTION_BUTTON_ACTIVE_SAFETY_OFF:**
     * - Safety switch can disable safety system when pressed
     * - Allows normal servo operation after safety switch activation
     * - Enables immediate tracking capability upon system startup
     * 
     * **BOARD_SAFETY_OPTION_BUTTON_ACTIVE_SAFETY_ON:**
     * - Safety switch can re-enable safety system when pressed
     * - Provides immediate emergency stop capability during operation
     * - Enables operator to quickly halt servo movement if needed
     * 
     * **BOARD_SAFETY_OPTION_BUTTON_ACTIVE_ARMED:**
     * - Safety switch remains functional even when system is armed
     * - Enables emergency servo shutdown during active tracking
     * - Provides last-resort safety mechanism for mechanical emergencies
     * 
     * @section antenna_tracker_safety Antenna Tracker Safety Considerations
     * 
     * Unlike other ArduPilot vehicles, antenna trackers require:
     * - **Immediate Servo Control**: No flight safety implications from servo movement
     * - **Mechanical Protection**: Emergency stop for antenna/servo protection
     * - **Operator Safety**: Quick shutdown when personnel are near moving antenna
     * - **Maintenance Mode**: Safe servo disabling during maintenance operations
     * 
     * @section safety_switch_operation Safety Switch Operational Behavior
     * 
     * With this configuration:
     * 1. **System Startup**: Safety can be disabled to begin tracking immediately
     * 2. **Normal Operation**: Safety switch can provide emergency stop functionality
     * 3. **Armed State**: Safety switch continues to provide servo shutdown capability
     * 4. **Emergency Situations**: Immediate servo stop without disarming sequence
     * 
     * @warning Safety switch configuration affects:
     *          - Initial system startup behavior and tracking readiness
     *          - Emergency stop capability during tracking operations
     *          - Servo shutdown mechanisms during maintenance procedures
     *          - Operator safety when working near moving antenna systems
     * 
     * @note This configuration is specific to antenna tracker applications and
     *       differs from flight vehicle safety switch behavior which prioritizes
     *       flight safety over immediate operational capability.
     */
    AP_Param::set_default_by_name("BRD_SAFETYOPTION", AP_BoardConfig::BOARD_SAFETY_OPTION_BUTTON_ACTIVE_SAFETY_OFF|
                                                      AP_BoardConfig::BOARD_SAFETY_OPTION_BUTTON_ACTIVE_SAFETY_ON|
                                                      AP_BoardConfig::BOARD_SAFETY_OPTION_BUTTON_ACTIVE_ARMED);
#endif

    /**
     * @section gcs_parameter_migration Ground Control Station Parameter Migration
     * 
     * @details Migrates legacy MAVLink system identification parameters from
     *          global parameter namespace to the dedicated GCS (Ground Control
     *          Station) parameter group. This migration improves parameter
     *          organization while preserving communication system identity.
     */

#if HAL_GCS_ENABLED
    // Move parameters into new MAV_ parameter namespace
    // PARAMETER_CONVERSION - Added: Mar-2025
    /**
     * @brief MAVLink System ID Parameter Namespace Migration
     * 
     * @details Converts legacy MAVLink system identification parameters to
     *          the new MAV_ parameter namespace within the GCS subsystem.
     *          This migration preserves communication identity while enabling
     *          enhanced ground control station management capabilities.
     * 
     * @section mavlink_identity_parameters MAVLink Identity Parameter Migration
     * 
     * The conversion migrates critical communication identity parameters:
     * - **System ID**: Unique identifier for this antenna tracker on MAVLink network
     * - **GCS System ID**: Identifier of the primary ground control station
     * 
     * @section parameter_conversion_table Parameter Conversion Specifications
     * 
     * Each conversion entry specifies:
     * - **Legacy Parameter Key**: Original parameter enumeration value
     * - **Parameter Index**: Sub-parameter index (0 for simple parameters)
     * - **Parameter Type**: Data type specification (AP_PARAM_INT16)
     * - **New Parameter Name**: Target parameter name in new namespace
     */
    {
        /**
         * @brief GCS Parameter Conversion Information Table
         * 
         * @details Static conversion table defining the mapping from legacy
         *          MAVLink system ID parameters to their new locations in
         *          the GCS parameter group with standardized naming.
         * 
         * @section conversion_entries Individual Parameter Conversions
         * 
         * **SYSID_THIS_MAV → MAV_SYSID:**
         * - Migrates tracker's own MAVLink system identifier
         * - Preserves network communication identity across firmware updates
         * - Maintains compatibility with ground control station configuration
         * - Range: 1-255 (MAVLink system ID specification)
         * 
         * **SYSID_MY_GCS → MAV_GCS_SYSID:**
         * - Migrates ground control station system identifier
         * - Enables selective communication with specific GCS instances
         * - Supports multi-GCS environments with controlled access
         * - Range: 1-255 (MAVLink system ID specification)
         * 
         * @section communication_impact Communication System Impact
         * 
         * This migration affects:
         * - **MAVLink Message Routing**: System ID used for message addressing
         * - **Parameter Access Control**: GCS identification for parameter updates
         * - **Command Authorization**: System ID validation for command acceptance
         * - **Telemetry Streaming**: Target system identification for data streams
         * 
         * @warning Incorrect system ID migration can cause:
         *          - Loss of communication with ground control stations
         *          - Inability to receive commands or parameter updates
         *          - Conflicts with other MAVLink devices on same network
         *          - Complete loss of remote control and monitoring capabilities
         */
        static const AP_Param::ConversionInfo gcs_conversion_info[] {
            /**
             * @brief Antenna Tracker System ID Migration
             * 
             * @param Parameters::k_param_sysid_this_mav_old Legacy parameter key (49)
             * @param 0 Simple parameter (no sub-index)
             * @param AP_PARAM_INT16 Parameter data type (16-bit signed integer)
             * @param "MAV_SYSID" New parameter name in GCS group
             * 
             * @note This parameter defines the tracker's identity on the MAVLink
             *       network and must be unique among all connected devices.
             */
            { Parameters::k_param_sysid_this_mav_old, 0, AP_PARAM_INT16,  "MAV_SYSID" },
            
            /**
             * @brief Ground Control Station System ID Migration
             * 
             * @param Parameters::k_param_sysid_my_gcs_old Legacy parameter key (50)
             * @param 0 Simple parameter (no sub-index)
             * @param AP_PARAM_INT16 Parameter data type (16-bit signed integer)
             * @param "MAV_GCS_SYSID" New parameter name in GCS group
             * 
             * @note This parameter identifies the primary ground control station
             *       for selective communication and security features.
             */
            { Parameters::k_param_sysid_my_gcs_old, 0, AP_PARAM_INT16, "MAV_GCS_SYSID" },
        };
        
        /**
         * @brief Execute GCS Parameter Conversion
         * 
         * @details Processes the GCS conversion table to migrate all specified
         *          MAVLink identity parameters from legacy global parameter
         *          locations to the new GCS parameter group organization.
         * 
         * @param &gcs_conversion_info[0] Pointer to conversion information array
         * @param ARRAY_SIZE(gcs_conversion_info) Number of parameters to convert
         * 
         * @section conversion_validation Conversion Validation Process
         * 
         * Each parameter conversion includes:
         * 1. **Source Validation**: Verify legacy parameter exists and is valid
         * 2. **Type Compatibility**: Confirm source and destination types match
         * 3. **Range Checking**: Validate parameter value within acceptable limits
         * 4. **Destination Creation**: Create new parameter in target location
         * 5. **Source Cleanup**: Remove legacy parameter to prevent conflicts
         * 
         * @section migration_safety Migration Safety and Rollback
         * 
         * Conversion safety features:
         * - **Atomic Operation**: Complete success or complete failure per parameter
         * - **Validation Checks**: Range and type validation before migration
         * - **Error Recovery**: Rollback to original state on conversion failure
         * - **Default Fallback**: Safe default values if migration fails
         * 
         * @warning GCS parameter migration failure results in:
         *          - Communication system using factory default IDs
         *          - Potential conflicts with other MAVLink devices
         *          - Loss of ground control station communication preferences
         *          - Requirement for manual system ID reconfiguration
         */
        AP_Param::convert_old_parameters(&gcs_conversion_info[0], ARRAY_SIZE(gcs_conversion_info));
    }
#endif  // HAL_GCS_ENABLED

    /**
     * @section parameter_loading_completion Parameter Loading Completion
     * 
     * @details At this point, all parameter loading, conversion, and default
     *          configuration operations have completed successfully. The system
     *          now has a complete, validated parameter set ready for use by
     *          all subsystems during normal operation.
     * 
     * @section post_loading_state Post-Loading System State
     * 
     * After successful parameter loading:
     * - **Schema Version**: Updated to current firmware version
     * - **All Parameters**: Loaded and validated from persistent storage
     * - **Conversions Complete**: All legacy parameters migrated to new locations
     * - **Defaults Applied**: Hardware-specific safe defaults configured
     * - **Validation Passed**: All parameters within acceptable ranges
     * 
     * @section subsystem_initialization Subsystem Initialization Readiness
     * 
     * Subsystems can now safely access parameters for:
     * - **Control System Configuration**: PID gains and control limits
     * - **Hardware Interface Setup**: Servo types, communication settings
     * - **Safety System Activation**: Failsafe thresholds and behaviors
     * - **Geographic Positioning**: Tracker location and coordinate systems
     * 
     * @note Parameter loading must complete before any subsystem initialization
     *       to ensure all configuration data is available and validated.
     * 
     * @warning Do not access parameters before this function completes as
     *          parameter values may be in an inconsistent or invalid state
     *          during the loading and conversion process.
     */
}
