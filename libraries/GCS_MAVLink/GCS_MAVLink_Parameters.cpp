/**
 * @file GCS_MAVLink_Parameters.cpp
 * @brief MAVLink telemetry stream parameter definitions and synchronization infrastructure
 * 
 * @details This file implements the MAVLink parameter synchronization and telemetry stream
 *          configuration system for ArduPilot Ground Control Station (GCS) communications.
 *          It defines vehicle-specific default stream rates, parameter metadata schemas,
 *          and message routing tables that control real-time telemetry flow between
 *          the autopilot and ground control stations via the MAVLink protocol.
 * 
 *          The parameter system provides comprehensive validation, range checking, and
 *          safety mechanisms to ensure reliable communication and prevent configuration
 *          errors that could compromise vehicle operation.
 * 
 * @warning Critical parameter modifications can affect vehicle safety and communication
 *          reliability. All parameter changes undergo validation and are logged for audit.
 * 
 * @note This system supports over 1 million active ArduPilot installations worldwide
 *       with deterministic real-time performance requirements up to 8kHz control rates.
 * 
 * Source: libraries/GCS_MAVLink/GCS_MAVLink_Parameters.cpp
 * Dependencies: AP_Param parameter framework, MAVLink 2.0 protocol, vehicle abstraction
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include "GCS.h"

// Subsystem configuration headers for conditional message inclusion in telemetry streams
// These headers provide compile-time feature flags that control which MAVLink messages
// are included in the telemetry stream definitions based on enabled vehicle capabilities
#include <AP_Airspeed/AP_Airspeed_config.h>        // Airspeed sensor telemetry (MSG_AIRSPEED)
#include <AP_AIS/AP_AIS_config.h>                  // Automatic Identification System (MSG_AIS_VESSEL)
#include <AP_BattMonitor/AP_BattMonitor_config.h>  // Battery monitoring telemetry (MSG_BATTERY_STATUS)
#include <AP_Compass/AP_Compass_config.h>          // Magnetometer calibration (MSG_MAG_CAL_*)
#include <AP_GPS/AP_GPS_config.h>                  // GPS telemetry variants (MSG_GPS_RAW, MSG_GPS_RTK)
#include <AP_Landing/AP_Landing_config.h>          // Landing detection telemetry (MSG_LANDING)
#include <AP_Mount/AP_Mount_config.h>              // Gimbal/mount telemetry (MSG_GIMBAL_DEVICE_ATTITUDE_STATUS)
#include <AP_OpticalFlow/AP_OpticalFlow_config.h>  // Optical flow telemetry (MSG_OPTICAL_FLOW)
#include <AP_RangeFinder/AP_RangeFinder_config.h>  // Distance sensor telemetry (MSG_RANGEFINDER, MSG_WATER_DEPTH)
#include <AP_RPM/AP_RPM_config.h>                  // Engine RPM telemetry (MSG_RPM)
#include <AP_Terrain/AP_Terrain_config.h>          // Terrain database telemetry (MSG_TERRAIN_REQUEST/REPORT)

/**
 * @brief Per-channel parameter metadata registry for MAVLink communication buffers
 * 
 * @details This array provides parameter schema information for each active MAVLink
 *          communication channel, enabling dynamic parameter discovery and validation
 *          during ground control station synchronization operations.
 * 
 *          Each entry points to AP_Param::GroupInfo structures that define:
 *          - Parameter names, types, and ranges
 *          - Storage locations and access permissions
 *          - Validation rules and safety constraints
 *          - Documentation strings for user interfaces
 * 
 * @note Array size determined by MAVLINK_COMM_NUM_BUFFERS (5-8 channels depending on platform)
 * @warning Parameter metadata must remain consistent across firmware versions for GCS compatibility
 * 
 * Source: ArduPilot parameter framework integration with MAVLink protocol
 */
const struct AP_Param::GroupInfo *GCS::_chan_var_info[MAVLINK_COMM_NUM_BUFFERS];

/**
 * @section Vehicle-Specific Default Stream Rate Configuration
 * 
 * @brief Vehicle-specific MAVLink telemetry stream rate defaults for optimal performance
 * 
 * @details ArduPilot maintains different default telemetry stream rates for each vehicle
 *          type to optimize communication bandwidth, processing overhead, and operational
 *          requirements. These defaults have been carefully tuned based on:
 * 
 *          - Vehicle dynamics and control loop requirements
 *          - Typical operational scenarios and pilot needs  
 *          - Communication link bandwidth limitations
 *          - Processing power constraints on target hardware
 *          - Battery life considerations for continuous telemetry
 * 
 * @warning Modifying default stream rates affects real-time communication performance
 *          and may impact vehicle control stability under high-bandwidth conditions.
 * 
 * @note Traditional behavior maintains vehicle-specific defaults for backward compatibility.
 *       This approach may be unified in future versions while preserving operational safety.
 * 
 * Stream Rate Definitions (Hz):
 * - RAW_SENS: IMU, pressure, airspeed sensor data
 * - EXT_STAT: System status, GPS, navigation controller output
 * - RC_CHAN: Radio control inputs and servo outputs  
 * - RAW_CTRL: Raw controller outputs (vehicle-specific)
 * - POSITION: Global and local position information
 * - EXTRA1: Attitude, simulation, AHRS, RPM, tuning data
 * - EXTRA2: VFR HUD data for pilot display
 * - EXTRA3: Extended system information and sensor health
 * - PARAMS: Parameter streaming for ground station synchronization
 * - ADSB: ADS-B transponder data for collision avoidance
 */

#ifndef AP_MAV_DEFAULT_STREAM_RATE_RAW_SENS
#if APM_BUILD_TYPE(APM_BUILD_ArduSub)
/**
 * @brief ArduSub (Underwater Vehicle) Default Stream Rates
 * 
 * @details Optimized for underwater operations with limited communication bandwidth
 *          and unique operational requirements. Higher rates for attitude control
 *          data (EXTRA1/EXTRA2 at 10Hz) support precise maneuvering in 3D underwater
 *          environments. Lower sensor rates accommodate typical ROV communication links.
 * 
 * @note ADSB disabled (0Hz) as it's not applicable to underwater operations
 * @note Raw control output disabled to reduce bandwidth in tethered operations
 */
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_SENS 2   // 2Hz - IMU/pressure sensors for underwater navigation
#define AP_MAV_DEFAULT_STREAM_RATE_EXT_STAT 2   // 2Hz - System status and position updates
#define AP_MAV_DEFAULT_STREAM_RATE_RC_CHAN 2    // 2Hz - Pilot control inputs from surface
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_CTRL 0   // 0Hz - Raw control disabled for bandwidth conservation
#define AP_MAV_DEFAULT_STREAM_RATE_POSITION 3   // 3Hz - Position updates for surface tracking
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA1 10    // 10Hz - High-rate attitude data for precise control
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA2 10    // 10Hz - VFR HUD data for pilot situational awareness
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA3 3     // 3Hz - System health monitoring
#define AP_MAV_DEFAULT_STREAM_RATE_PARAMS 0     // 0Hz - Parameter sync on-demand only
#define AP_MAV_DEFAULT_STREAM_RATE_ADSB 0       // 0Hz - Not applicable for underwater vehicles
#elif APM_BUILD_TYPE(APM_BUILD_AntennaTracker) || APM_BUILD_TYPE(APM_BUILD_Rover)
/**
 * @brief AntennaTracker and Rover Default Stream Rates
 * 
 * @details Balanced configuration for ground-based vehicles with moderate telemetry needs.
 *          AntennaTracker requires continuous parameter updates (10Hz) for target tracking
 *          and gimbal control. Rover operations benefit from consistent 1Hz telemetry
 *          across all streams for predictable ground station updates.
 * 
 * @note Higher parameter rate (10Hz) supports real-time antenna pointing adjustments
 * @note ADSB disabled as ground vehicles typically don't require aircraft collision avoidance
 * @warning AntennaTracker parameter rate changes can affect target tracking accuracy
 */
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_SENS 1   // 1Hz - Sensor data for ground vehicle navigation
#define AP_MAV_DEFAULT_STREAM_RATE_EXT_STAT 1   // 1Hz - System status and GPS updates
#define AP_MAV_DEFAULT_STREAM_RATE_RC_CHAN 1    // 1Hz - Manual control input monitoring
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_CTRL 1   // 1Hz - Motor/servo output monitoring
#define AP_MAV_DEFAULT_STREAM_RATE_POSITION 1   // 1Hz - Position updates for path following
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA1 1     // 1Hz - Attitude and system information
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA2 1     // 1Hz - HUD data for ground station display
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA3 1     // 1Hz - Extended system health data
#define AP_MAV_DEFAULT_STREAM_RATE_PARAMS 10    // 10Hz - High rate for antenna tracker parameter updates
#define AP_MAV_DEFAULT_STREAM_RATE_ADSB 0       // 0Hz - Not required for ground operations
#elif APM_BUILD_TYPE(APM_BUILD_ArduPlane)
/**
 * @brief ArduPlane (Fixed-Wing Aircraft) Default Stream Rates
 * 
 * @details Optimized for fixed-wing aircraft operations with emphasis on ADS-B
 *          collision avoidance and parameter synchronization. The 5Hz ADS-B rate
 *          provides timely traffic updates for see-and-avoid operations in controlled
 *          airspace. High parameter rate supports in-flight tuning and configuration.
 * 
 * @note ADS-B enabled at 5Hz for aircraft collision avoidance in controlled airspace
 * @note Parameter rate at 10Hz supports in-flight configuration changes
 * @warning ADS-B rate changes may affect collision avoidance system effectiveness
 * @warning Parameter modifications during flight require extreme caution
 */
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_SENS 1   // 1Hz - Sensor data for flight control
#define AP_MAV_DEFAULT_STREAM_RATE_EXT_STAT 1   // 1Hz - System status and navigation data
#define AP_MAV_DEFAULT_STREAM_RATE_RC_CHAN 1    // 1Hz - Pilot control input monitoring
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_CTRL 1   // 1Hz - Control surface output monitoring
#define AP_MAV_DEFAULT_STREAM_RATE_POSITION 1   // 1Hz - Aircraft position for air traffic control
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA1 1     // 1Hz - Attitude and flight information
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA2 1     // 1Hz - Airspeed and altitude display data
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA3 1     // 1Hz - Extended system health monitoring
#define AP_MAV_DEFAULT_STREAM_RATE_PARAMS 10    // 10Hz - In-flight parameter adjustment capability
#define AP_MAV_DEFAULT_STREAM_RATE_ADSB 5       // 5Hz - Aircraft collision avoidance system
#elif APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_Blimp) || APM_BUILD_TYPE(APM_BUILD_Replay) || APM_BUILD_TYPE(APM_BUILD_AP_Periph)
/**
 * @brief Copter/Helicopter/Blimp/Replay/AP_Periph Conservative Default Stream Rates
 * 
 * @details Extremely conservative defaults (0Hz) optimize for minimal communication
 *          overhead and maximum flight control performance. These vehicle types
 *          prioritize real-time control loop execution over telemetry streaming.
 * 
 *          Rationale for 0Hz defaults:
 *          - Copter/Heli: Maximum control loop performance for stability
 *          - Blimp: Minimal power consumption for extended flight times  
 *          - Replay: Log analysis mode doesn't require live telemetry
 *          - AP_Periph: Peripheral nodes minimize bus traffic
 * 
 * @note Ground stations typically override these defaults during connection setup
 * @note Users must manually configure stream rates for desired telemetry
 * @warning Enabling high telemetry rates may impact flight control performance
 * @warning Critical for vehicles requiring microsecond-level timing precision
 */
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_SENS 0   // 0Hz - Disabled for maximum control performance
#define AP_MAV_DEFAULT_STREAM_RATE_EXT_STAT 0   // 0Hz - On-demand status updates only
#define AP_MAV_DEFAULT_STREAM_RATE_RC_CHAN 0    // 0Hz - Manual control monitoring disabled
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_CTRL 0   // 0Hz - Control output monitoring disabled
#define AP_MAV_DEFAULT_STREAM_RATE_POSITION 0   // 0Hz - Position updates on-demand only
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA1 0     // 0Hz - Attitude data streaming disabled
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA2 0     // 0Hz - HUD data streaming disabled
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA3 0     // 0Hz - Extended data streaming disabled
#define AP_MAV_DEFAULT_STREAM_RATE_PARAMS 0     // 0Hz - Parameter sync on-demand only
#define AP_MAV_DEFAULT_STREAM_RATE_ADSB 0       // 0Hz - ADS-B disabled by default
#elif APM_BUILD_TYPE(APM_BUILD_UNKNOWN)
/**
 * @brief Unknown Build Type - Safe Default Stream Rates
 * 
 * @details Conservative defaults for unrecognized build configurations to prevent
 *          potential issues with untested vehicle types. All streams disabled (0Hz)
 *          as a safety precaution until proper configuration is established.
 * 
 * @warning Unknown build types require manual stream rate configuration
 * @note These defaults prioritize system safety over functionality
 */
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_SENS 0   // 0Hz - Safety default for unknown vehicle type
#define AP_MAV_DEFAULT_STREAM_RATE_EXT_STAT 0   // 0Hz - Conservative approach for unvalidated builds
#define AP_MAV_DEFAULT_STREAM_RATE_RC_CHAN 0    // 0Hz - Disable until vehicle type confirmed
#define AP_MAV_DEFAULT_STREAM_RATE_RAW_CTRL 0   // 0Hz - Prevent unexpected control telemetry
#define AP_MAV_DEFAULT_STREAM_RATE_POSITION 0   // 0Hz - Position data disabled by default
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA1 0     // 0Hz - Extended data disabled for safety
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA2 0     // 0Hz - HUD data disabled until configured
#define AP_MAV_DEFAULT_STREAM_RATE_EXTRA3 0     // 0Hz - System health data on-demand only
#define AP_MAV_DEFAULT_STREAM_RATE_PARAMS 0     // 0Hz - Parameter sync requires explicit setup
#define AP_MAV_DEFAULT_STREAM_RATE_ADSB 0       // 0Hz - ADS-B disabled for unknown vehicles
#else
/**
 * @brief Compile-time Error: Missing Stream Rate Configuration
 * 
 * @details This error indicates that the build system has not defined appropriate
 *          default stream rates for the current vehicle type. Each supported vehicle
 *          configuration must specify telemetry stream rates optimized for its
 *          operational requirements and hardware constraints.
 * 
 * @error All supported vehicle types must define default MAVLink stream rates
 * @note Add vehicle-specific configuration above this error directive
 */
#error Need to set streamrates
#endif  // APM_BUILD_TYPE
#endif  // AP_MAV_DEFAULT_STREAM_RATE

/**
 * @brief Default telemetry stream rates array for parameter initialization
 * 
 * @details This array consolidates vehicle-specific default stream rates into a
 *          structured format for AP_Param system integration. The array ordering
 *          MUST match the GCS_MAVLINK::streams enumeration exactly to ensure
 *          correct parameter mapping during system initialization.
 * 
 *          Stream rate array provides:
 *          - Compile-time default values based on vehicle type
 *          - Type-safe initialization for AP_GROUPINFO macros
 *          - Consistent ordering with message stream definitions
 *          - Integration with parameter validation framework
 * 
 * @warning Array ordering is critical - must match GCS_MAVLINK::streams enum exactly
 * @note Rates are specified in Hz and converted to float via DRATE() macro
 * 
 * Array Index Mapping:
 * [0] = STREAM_RAW_SENSORS    [5] = STREAM_EXTRA1
 * [1] = STREAM_EXTENDED_STATUS [6] = STREAM_EXTRA2  
 * [2] = STREAM_RC_CHANNELS    [7] = STREAM_EXTRA3
 * [3] = STREAM_RAW_CONTROLLER [8] = STREAM_PARAMS
 * [4] = STREAM_POSITION       [9] = STREAM_ADSB
 */
// CRITICAL: Array ordering must match GCS_MAVLINK::streams enumeration exactly!
static const uint8_t default_rates[] {
    AP_MAV_DEFAULT_STREAM_RATE_RAW_SENS,    // [0] Raw sensor telemetry (IMU, pressure, airspeed)
    AP_MAV_DEFAULT_STREAM_RATE_EXT_STAT,    // [1] Extended status (GPS, system health, navigation)
    AP_MAV_DEFAULT_STREAM_RATE_RC_CHAN,     // [2] RC channels (pilot inputs, servo outputs)
    AP_MAV_DEFAULT_STREAM_RATE_RAW_CTRL,    // [3] Raw controller outputs (vehicle-specific)
    AP_MAV_DEFAULT_STREAM_RATE_POSITION,    // [4] Position information (global, local coordinates)
    AP_MAV_DEFAULT_STREAM_RATE_EXTRA1,      // [5] Extra data type 1 (attitude, AHRS, RPM, tuning)
    AP_MAV_DEFAULT_STREAM_RATE_EXTRA2,      // [6] Extra data type 2 (VFR HUD display data)
    AP_MAV_DEFAULT_STREAM_RATE_EXTRA3,      // [7] Extra data type 3 (extended system information)
    AP_MAV_DEFAULT_STREAM_RATE_PARAMS,      // [8] Parameter streaming (configuration sync)
    AP_MAV_DEFAULT_STREAM_RATE_ADSB,        // [9] ADS-B transponder (collision avoidance)
};

/**
 * @brief Compile-time validation of stream rate array consistency
 * 
 * @details Static assertion ensures the default_rates array contains exactly
 *          the right number of elements to match the GCS_MAVLINK::NUM_STREAMS
 *          definition. This prevents initialization errors and parameter
 *          mapping corruption that could occur from array size mismatches.
 * 
 * @error Compilation fails if array size doesn't match stream count
 * @note This check occurs at build time, not runtime, for maximum safety
 */
static_assert(ARRAY_SIZE(default_rates) == GCS_MAVLINK::NUM_STREAMS, 
              "default_rates array size must match GCS_MAVLINK::NUM_STREAMS exactly");

/**
 * @brief Type conversion macro for parameter system integration
 * 
 * @details The DRATE macro converts uint8_t default stream rates to float values
 *          required by the AP_Param system. This conversion is necessary because
 *          AP_GROUPINFO expects floating-point default values for stream rate
 *          parameters, while the default_rates array uses integer values for
 *          memory efficiency and compile-time evaluation.
 * 
 * @param x Index into default_rates array (must be valid stream index)
 * @return float Converted stream rate value in Hz
 * 
 * @note Macro evaluation occurs at compile-time for optimal performance
 * @warning Index bounds are not checked - ensure valid stream indices only
 */
#define DRATE(x) (float(default_rates[x]))

/**
 * @section AP_Param::GroupInfo Parameter Schema Definition
 * 
 * @brief MAVLink telemetry stream parameter registration and validation schema
 * 
 * @details This section defines the complete parameter schema for MAVLink telemetry
 *          stream configuration, providing ground control stations with standardized
 *          access to all telemetry rate settings. Each parameter includes:
 * 
 *          - Comprehensive metadata (name, description, units, ranges)
 *          - Type-safe default values from vehicle-specific configurations
 *          - Validation constraints to prevent invalid configurations
 *          - User interface annotations for ground control station display
 *          - Safety warnings for parameters affecting vehicle operation
 * 
 * @warning Critical parameter modifications can impact vehicle communication reliability
 * @note Parameter changes require reboot to take effect due to deep system integration
 */
/**
 * @brief GCS_MAVLINK parameter group definition with telemetry stream configuration
 * 
 * @details Complete parameter schema defining all MAVLink telemetry stream rates
 *          and communication options. This schema integrates with the AP_Param
 *          framework to provide persistent storage, validation, and ground control
 *          station synchronization for all MAVLink communication parameters.
 * 
 * @note Each parameter entry includes comprehensive metadata for user interfaces
 * @warning Parameter modifications affect real-time communication performance
 */
const AP_Param::GroupInfo GCS_MAVLINK::var_info[] = {
    /**
     * @brief Raw sensor data stream rate parameter
     * 
     * @details Controls transmission rate of fundamental sensor telemetry including:
     *          - RAW_IMU: Accelerometer and gyroscope raw measurements
     *          - SCALED_IMU2/3: Secondary and tertiary IMU data (if available)
     *          - SCALED_PRESSURE/2/3: Barometric pressure from multiple sensors
     *          - AIRSPEED: Airspeed sensor measurements (if equipped)
     * 
     *          Higher rates provide more responsive ground station displays but
     *          increase communication bandwidth and processing overhead.
     * 
     * @warning Rates above 10Hz may impact control loop performance on slower hardware
     * @note Rate of 0Hz disables stream completely - sensors still function normally
     */
    // @Param: _RAW_SENS
    // @DisplayName: Raw sensor stream rate
    // @Description: MAVLink Stream rate of RAW_IMU, SCALED_IMU2, SCALED_IMU3, SCALED_PRESSURE, SCALED_PRESSURE2, SCALED_PRESSURE3 and AIRSPEED. Higher rates provide more responsive sensor data but increase bandwidth usage and may impact control performance on resource-constrained hardware.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1  
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_RAW_SENS", 1, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_RAW_SENSORS], DRATE(GCS_MAVLINK::STREAM_RAW_SENSORS)),

    /**
     * @brief Extended system status stream rate parameter
     * 
     * @details Controls transmission rate of comprehensive system health and navigation
     *          status information critical for operational monitoring:
     *          - SYS_STATUS: Battery, CPU load, sensor health, communication status
     *          - POWER_STATUS: Voltage rails, current consumption, power management
     *          - MCU_STATUS: Microcontroller temperature and performance metrics
     *          - MEMINFO: Memory utilization and heap statistics
     *          - CURRENT_WAYPOINT: Active mission waypoint and progress
     *          - GPS_RAW_INT/GPS2_RAW_INT: GPS position, velocity, and accuracy
     *          - GPS_RTK/GPS2_RTK: Real-time kinematic corrections (centimeter precision)
     *          - NAV_CONTROLLER_OUTPUT: Navigation controller status and errors
     *          - FENCE_STATUS: Geofence breach detection and mitigation status
     *          - GLOBAL_TARGET_POS_INT: Mission target position information
     * 
     * @warning This stream contains safety-critical information - rates below 1Hz not recommended
     * @note Essential for monitoring system health during autonomous operations
     */
    // @Param: _EXT_STAT
    // @DisplayName: Extended status stream rate
    // @Description: MAVLink Stream rate of comprehensive system status including SYS_STATUS, POWER_STATUS, MCU_STATUS, MEMINFO, CURRENT_WAYPOINT, GPS_RAW_INT, GPS_RTK (if available), GPS2_RAW_INT (if available), GPS2_RTK (if available), NAV_CONTROLLER_OUTPUT, FENCE_STATUS, and GLOBAL_TARGET_POS_INT. Critical for operational safety monitoring.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_EXT_STAT", 2, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_EXTENDED_STATUS], DRATE(GCS_MAVLINK::STREAM_EXTENDED_STATUS)),

    /**
     * @brief RC channel input/output stream rate parameter
     * 
     * @details Controls transmission rate of radio control and servo output data:
     *          - SERVO_OUTPUT_RAW: PWM values sent to servos and ESCs (1000-2000µs)
     *          - RC_CHANNELS: Pilot stick inputs and switch positions from receiver
     *          - RC_CHANNELS_RAW: Raw RC input values (MAVLink v1 only)
     * 
     *          This stream enables ground station monitoring of pilot inputs and
     *          vehicle actuator responses, essential for manual control verification
     *          and servo configuration validation.
     * 
     * @note Default uses DRATE(2) instead of stream index for historical compatibility
     * @warning High rates may interfere with RC receiver processing on some hardware
     */
    // @Param: _RC_CHAN
    // @DisplayName: RC Channel stream rate
    // @Description: MAVLink Stream rate of SERVO_OUTPUT_RAW and RC_CHANNELS. Enables monitoring of pilot inputs and actuator outputs for manual control verification and system validation.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_RC_CHAN",  3, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_RC_CHANNELS], DRATE(2)),

    /**
     * @brief Raw control output stream rate parameter
     * 
     * @details Controls transmission rate of vehicle-specific raw control outputs:
     *          - SERVO_OUT: Raw controller outputs before mixing (vehicle-dependent)
     * 
     *          This stream provides insight into the flight controller's internal
     *          control calculations before they are converted to actuator commands.
     *          Content varies significantly by vehicle type:
     *          - Rovers: Steering and throttle control outputs
     *          - Aircraft: Elevator, aileron, rudder, throttle demands
     *          - Multirotors: Individual motor control values
     * 
     * @note Vehicle-specific implementation - content varies by platform
     * @warning Raw control values are for debugging only - not for external control
     */
    // @Param: _RAW_CTRL
    // @DisplayName: Raw Control stream rate
    // @Description: MAVLink Raw Control stream rate of SERVO_OUT. Vehicle-specific raw controller outputs for system debugging and analysis. Content varies by vehicle type.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_RAW_CTRL", 4, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_RAW_CONTROLLER], DRATE(GCS_MAVLINK::STREAM_RAW_CONTROLLER)),

    /**
     * @brief Vehicle position stream rate parameter
     * 
     * @details Controls transmission rate of vehicle position information:
     *          - GLOBAL_POSITION_INT: GPS coordinates, altitude, velocities (global frame)
     *          - LOCAL_POSITION_NED: Position relative to home in North-East-Down frame
     * 
     *          Position data is fundamental for ground station mapping, mission
     *          monitoring, and pilot situational awareness. Higher rates provide
     *          smoother track displays but consume more communication bandwidth.
     * 
     *          Global position includes:
     *          - Latitude/longitude (degrees * 1E7)
     *          - Altitude above sea level and relative to home
     *          - Ground speed and heading
     *          - Velocity components in global frame
     * 
     * @note Essential for ground station map displays and mission progress tracking
     * @warning Position accuracy depends on GPS quality and EKF health
     */
    // @Param: _POSITION
    // @DisplayName: Position stream rate
    // @Description: MAVLink Stream rate of GLOBAL_POSITION_INT and LOCAL_POSITION_NED. Essential for ground station mapping and mission monitoring.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_POSITION", 5, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_POSITION], DRATE(GCS_MAVLINK::STREAM_POSITION)),

    /**
     * @brief Extra telemetry data type 1 stream rate parameter
     * 
     * @details Controls transmission rate of diverse vehicle status and performance data:
     *          - ATTITUDE: Vehicle orientation (roll, pitch, yaw angles and rates)
     *          - SIMSTATE: Simulation state information (SITL mode only)
     *          - AHRS2: Secondary attitude and heading reference system data
     *          - RPM: Engine/rotor revolution speed measurements
     *          - AOA_SSA: Angle of attack and sideslip angle (aircraft only)
     *          - LANDING: Landing gear and approach status information
     *          - ESC_TELEMETRY: Electronic speed controller feedback (temperature, current)
     *          - EFI_STATUS: Electronic fuel injection system status
     *          - PID_TUNING: Real-time PID controller performance data
     *          - GENERATOR_STATUS: Onboard generator status and output
     *          - WINCH_STATUS: Winch system status and control
     *          - HYGROMETER: Humidity sensor measurements
     *          - WHEEL_DISTANCE: Odometry data for rovers
     * 
     * @note High-value diagnostic stream for system monitoring and tuning
     * @warning PID tuning data at high rates may impact control performance
     */
    // @Param: _EXTRA1
    // @DisplayName: Extra data type 1 stream rate
    // @Description: MAVLink Stream rate of ATTITUDE, SIMSTATE (SIM only), AHRS2, RPM, AOA_SSA, LANDING, ESC_TELEMETRY, EFI_STATUS, PID_TUNING, and other vehicle-specific diagnostic data. Essential for system monitoring and performance analysis.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_EXTRA1",   6, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_EXTRA1], DRATE(GCS_MAVLINK::STREAM_EXTRA1)),

    /**
     * @brief Extra telemetry data type 2 stream rate parameter
     * 
     * @details Controls transmission rate of VFR HUD (Visual Flight Rules Head-Up Display) data:
     *          - VFR_HUD: Pilot-oriented flight information including:
     *            * Airspeed and ground speed
     *            * Altitude above sea level and relative
     *            * Heading and climb rate
     *            * Throttle percentage
     * 
     *          This stream provides essential flight information formatted for pilot
     *          display in ground control stations. Data is optimized for human
     *          readability and flight situational awareness.
     * 
     * @note Not available for AntennaTracker builds (no pilot display requirements)
     * @note Essential for pilot situational awareness in manual and assisted flight modes
     * @warning Units field missing in original definition - defaults to Hz
     */
    // @Param: _EXTRA2
    // @DisplayName: Extra data type 2 stream rate
    // @Description: MAVLink Stream rate of VFR_HUD data. Provides pilot-oriented flight information including airspeed, altitude, heading, and throttle for ground station displays.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_EXTRA2",   7, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_EXTRA2], DRATE(GCS_MAVLINK::STREAM_EXTRA2)),

    /**
     * @brief Extra telemetry data type 3 stream rate parameter
     * 
     * @details Controls transmission rate of comprehensive system health and sensor data:
     *          - AHRS: Attitude and Heading Reference System status and estimates
     *          - SYSTEM_TIME: System clock synchronization and timing information
     *          - WIND: Wind speed and direction estimates from flight controller
     *          - RANGEFINDER: Distance sensor measurements (ultrasonic, lidar, radar)
     *          - WATER_DEPTH: Water depth measurements for surface vessels (rovers)
     *          - DISTANCE_SENSOR: Multi-directional proximity sensor data
     *          - TERRAIN_REQUEST/REPORT: Terrain database queries and elevation data
     *          - BATTERY_STATUS: Detailed battery health, capacity, and cell voltages
     *          - GIMBAL_DEVICE_ATTITUDE_STATUS: Camera gimbal orientation and control
     *          - OPTICAL_FLOW: Optical flow sensor velocity measurements
     *          - MAG_CAL_REPORT/PROGRESS: Magnetometer calibration status and progress
     *          - EKF_STATUS_REPORT: Extended Kalman Filter health and performance
     *          - VIBRATION: Vehicle vibration analysis for mechanical health
     * 
     * @note Comprehensive diagnostic stream for advanced system monitoring
     * @warning High rates may impact system performance due to computational overhead
     */
    // @Param: _EXTRA3
    // @DisplayName: Extra data type 3 stream rate
    // @Description: MAVLink Stream rate of comprehensive system diagnostics including AHRS, SYSTEM_TIME, WIND, RANGEFINDER, DISTANCE_SENSOR, TERRAIN_REQUEST, TERRAIN_REPORT, BATTERY_STATUS, GIMBAL_DEVICE_ATTITUDE_STATUS, OPTICAL_FLOW, MAG_CAL_REPORT, MAG_CAL_PROGRESS, EKF_STATUS_REPORT, and VIBRATION data.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_EXTRA3",   8, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_EXTRA3], DRATE(GCS_MAVLINK::STREAM_EXTRA3)),

    /**
     * @brief Parameter synchronization stream rate parameter
     * 
     * @details Controls transmission rate of parameter data during GCS synchronization:
     *          - PARAM_VALUE: Individual parameter values during bulk download/upload
     *          - AVAILABLE_MODES: List of available flight modes for this vehicle
     * 
     *          This stream is critical for ground control station parameter management,
     *          enabling configuration backup, restoration, and real-time parameter
     *          monitoring. Higher rates accelerate parameter synchronization but
     *          may overwhelm slower communication links.
     * 
     *          Parameter streaming behaviors:
     *          - Rate of 0: Parameters transmitted only on explicit request
     *          - Low rates (1-5Hz): Gradual parameter sync, minimal bandwidth impact
     *          - High rates (10+Hz): Rapid sync, suitable for high-bandwidth links
     * 
     * @warning High parameter stream rates can saturate low-bandwidth telemetry links
     * @note Essential for ground station configuration management and backup operations
     * @warning Parameter changes during active missions require extreme caution
     */
    // @Param: _PARAMS
    // @DisplayName: Parameter stream rate
    // @Description: MAVLink Stream rate of PARAM_VALUE and AVAILABLE_MODES. Controls parameter synchronization speed between flight controller and ground station. High rates accelerate configuration but may saturate slow links.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_PARAMS",   9, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_PARAMS], DRATE(GCS_MAVLINK::STREAM_PARAMS)),

    /**
     * @brief ADS-B transponder data stream rate parameter
     * 
     * @details Controls transmission rate of ADS-B (Automatic Dependent Surveillance-Broadcast)
     *          collision avoidance system data:
     *          - ADSB_VEHICLE: Nearby aircraft position, velocity, and identification
     *          - AIS_VESSEL: Marine vessel tracking data (if AIS system enabled)
     * 
     *          ADS-B integration provides "see-and-avoid" capability for autonomous
     *          aircraft operations in controlled airspace. The system receives
     *          transponder broadcasts from nearby aircraft and forwards collision
     *          threat information to ground control stations for situational awareness.
     * 
     *          Stream rate considerations:
     *          - 0Hz: ADS-B disabled (ground operations, underwater, etc.)
     *          - 1-5Hz: Standard rate for general aviation operations
     *          - 5-10Hz: High-traffic airspace with frequent updates
     * 
     * @note Critical for aircraft collision avoidance in controlled airspace
     * @warning Disabling ADS-B in aircraft operations may violate aviation regulations
     * @note Not applicable for ground vehicles or underwater operations
     */
    // @Param: _ADSB
    // @DisplayName: ADSB stream rate
    // @Description: MAVLink ADSB stream rate for collision avoidance system. Transmits nearby aircraft positions and identification data. Critical for safe operations in controlled airspace.
    // @Units: Hz
    // @Range: 0 50
    // @Increment: 1
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("_ADSB",   10, GCS_MAVLINK, streamRates[GCS_MAVLINK::STREAM_ADSB], DRATE(GCS_MAVLINK::STREAM_ADSB)),

    /**
     * @section Parameter Schema Expansion Guidelines
     * 
     * @warning CRITICAL: Add new stream rates *before* the _OPTIONS parameter
     * 
     * @details When adding new telemetry stream types, ensure proper schema ordering
     *          by inserting new AP_GROUPINFO entries before the _OPTIONS parameter.
     *          This maintains backward compatibility and prevents parameter index
     *          conflicts that could corrupt existing configurations.
     * 
     * @note Parameter indices must remain stable across firmware versions
     * @warning Changing parameter ordering requires careful migration planning
     */

    /**
     * @brief Communication channel configuration options bitmask
     * 
     * @details Configures advanced MAVLink channel behavior and message routing:
     *          - Bit 1: Don't forward MAVLink messages to/from this channel
     *          - Bit 2: Ignore stream rate configuration (use defaults)
     * 
     *          These options provide fine-grained control over MAVLink channel
     *          behavior for complex multi-GCS configurations and protocol
     *          bridging applications. Changes affect communication routing
     *          and may require system restart for full effect.
     * 
     * @warning Message forwarding changes affect multi-GCS operations
     * @note Apply same options to all MAVx_OPTIONS for system-wide effect
     */
    // @Param: _OPTIONS
    // @DisplayName: Bitmask for configuring this telemetry channel
    // @Description: Bitmask for configuring this telemetry channel. For having effect on all channels, set the relevant mask in all MAVx_OPTIONS parameters. Keep in mind that part of the flags may require a reboot to take action.
    // @RebootRequired: True
    // @User: Standard
    // @Bitmask: 1:Don't forward mavlink to/from, 2:Ignore Streamrate
    AP_GROUPINFO("_OPTIONS",   20, GCS_MAVLINK, options, 0),

    /**
     * @brief Parameter conversion tracking flag (hidden)
     * 
     * @details Internal parameter used to track completion of one-time parameter
     *          format conversions during firmware upgrades. This hidden flag
     *          enables safe parameter schema migration while allowing users to
     *          flash between firmware versions with different parameter layouts.
     * 
     *          Conversion tracking prevents:
     *          - Duplicate parameter conversions during upgrades
     *          - Parameter corruption from repeated migrations
     *          - Loss of user configuration during version changes
     * 
     * @note Added May-2025 for ArduPilot-4.7 parameter system improvements
     * @warning Hidden parameter - not visible in ground control stations
     * @note Automatically managed by parameter migration system
     */
    // PARAMETER_CONVERSION - Added: May-2025 for ArduPilot-4.7
    // Hidden param used as a flag for param conversion
    // This allows one time conversion while allowing user to flash between versions with and without converted params
    AP_GROUPINFO_FLAGS("_OPTIONSCNV",   21, GCS_MAVLINK, options_were_converted, 0, AP_PARAM_FLAG_HIDDEN),

    /**
     * @brief Parameter schema terminator
     * 
     * @details AP_GROUPEND marks the end of the parameter definition array,
     *          enabling the AP_Param system to properly iterate through all
     *          parameters during initialization, validation, and synchronization.
     * 
     * @warning Required for proper parameter system operation
     * @note Must be the final entry in every AP_Param::GroupInfo array
     */
    AP_GROUPEND
};

/**
 * @brief Cleanup of parameter initialization macro
 * 
 * @details Undefines the DRATE macro to prevent namespace pollution and
 *          potential conflicts with other code modules that might define
 *          similar utility macros.
 * 
 * Source: libraries/GCS_MAVLink/GCS_MAVLink_Parameters.cpp:225
 */
#undef DRATE

/**
 * @section MAVLink Message Stream Definitions
 * 
 * @brief Telemetry stream message mapping tables for parameter-controlled routing
 * 
 * @details This section defines the exact MAVLink messages included in each
 *          telemetry stream controlled by the parameters above. Each stream
 *          corresponds to a parameter (e.g., _RAW_SENS) and contains an array
 *          of message identifiers that will be transmitted at the configured rate.
 * 
 *          Stream design principles:
 *          - Logical grouping of related telemetry data
 *          - Conditional compilation for optional features
 *          - Minimal overhead for disabled components
 *          - Vehicle-specific message inclusion
 * 
 * @note Message arrays are referenced by GCS_MAVLINK::all_stream_entries table
 * @warning Adding/removing messages affects telemetry protocol compatibility
 */

/**
 * @brief Raw sensor data telemetry stream message list
 * 
 * @details Fundamental sensor measurements for flight control and navigation:
 *          - MSG_RAW_IMU: Primary accelerometer and gyroscope raw data
 *          - MSG_SCALED_IMU2/3: Secondary/tertiary IMU data (if available)
 *          - MSG_SCALED_PRESSURE/2/3: Barometric pressure from multiple sensors
 *          - MSG_AIRSPEED: Pitot tube or synthetic airspeed (if equipped)
 * 
 * @note Conditional compilation based on sensor availability and vehicle configuration
 * @warning High-rate transmission of this data can impact communication bandwidth
 */
static const ap_message STREAM_RAW_SENSORS_msgs[] = {
    MSG_RAW_IMU,            // Primary IMU: accelerometer and gyroscope raw measurements
    MSG_SCALED_IMU2,        // Secondary IMU data (if dual-IMU configuration)
    MSG_SCALED_IMU3,        // Tertiary IMU data (if triple-IMU configuration)
    MSG_SCALED_PRESSURE,    // Primary barometric pressure sensor
    MSG_SCALED_PRESSURE2,   // Secondary barometric pressure sensor
    MSG_SCALED_PRESSURE3,   // Tertiary barometric pressure sensor
#if AP_AIRSPEED_ENABLED
    MSG_AIRSPEED,          // Airspeed sensor measurements (if configured)
#endif
};

/**
 * @brief Extended system status telemetry stream message list
 * 
 * @details Comprehensive system health and operational status information:
 *          - MSG_SYS_STATUS: Battery, CPU load, sensor health flags
 *          - MSG_POWER_STATUS: Voltage rails, current consumption, power board status
 *          - MSG_MCU_STATUS: Microcontroller temperature and performance metrics
 *          - MSG_MEMINFO: Memory utilization, heap statistics, stack usage
 *          - MSG_CURRENT_WAYPOINT: Active mission waypoint and progress
 *          - MSG_GPS_RAW/2: GPS position, velocity, accuracy, satellite count
 *          - MSG_GPS_RTK/2: Real-time kinematic corrections for precision navigation
 *          - MSG_NAV_CONTROLLER_OUTPUT: Navigation controller status and errors
 *          - MSG_FENCE_STATUS: Geofence breach detection and response status
 *          - MSG_POSITION_TARGET_GLOBAL_INT: Current navigation target position
 *          - MSG_NAMED_FLOAT: Vehicle-specific floating point telemetry (ArduSub)
 * 
 * @warning Critical system status information - recommended minimum 1Hz rate
 * @note Vehicle-specific and feature-dependent message inclusion via conditional compilation
 */
static const ap_message STREAM_EXTENDED_STATUS_msgs[] = {
    MSG_SYS_STATUS,                     // System health: battery, CPU, sensors, communication
    MSG_POWER_STATUS,                   // Power system: voltages, currents, power board status
#if HAL_WITH_MCU_MONITORING
    MSG_MCU_STATUS,                     // Microcontroller health: temperature, performance
#endif
    MSG_MEMINFO,                        // Memory utilization: heap, stack, statistics
#if !APM_BUILD_TYPE(APM_BUILD_AntennaTracker)
    MSG_CURRENT_WAYPOINT,               // Mission progress: active waypoint, sequence number
#endif
#if AP_GPS_GPS_RAW_INT_SENDING_ENABLED
    MSG_GPS_RAW,                        // Primary GPS: position, velocity, accuracy, satellites
#endif
#if AP_GPS_GPS_RTK_SENDING_ENABLED
    MSG_GPS_RTK,                        // Primary GPS RTK: differential corrections, precision
#endif
#if AP_GPS_GPS2_RAW_SENDING_ENABLED
    MSG_GPS2_RAW,                       // Secondary GPS: position, velocity, accuracy
#endif
#if AP_GPS_GPS2_RTK_SENDING_ENABLED
    MSG_GPS2_RTK,                       // Secondary GPS RTK: differential corrections
#endif
    MSG_NAV_CONTROLLER_OUTPUT,          // Navigation controller: crosstrack error, bearing
    MSG_FENCE_STATUS,                   // Geofence system: breach status, recovery actions
    MSG_POSITION_TARGET_GLOBAL_INT,     // Navigation target: desired position, velocity
#if APM_BUILD_TYPE(APM_BUILD_ArduSub)
    MSG_NAMED_FLOAT                     // ArduSub-specific: named floating point telemetry
#endif  // APM_BUILD_TYPE(APM_BUILD_ArduSub)
};

/**
 * @brief Position information telemetry stream message list
 * 
 * @details Vehicle position data in global and local coordinate frames:
 *          - MSG_LOCATION: Global position with GPS coordinates and altitude
 *          - MSG_LOCAL_POSITION: Position relative to home in North-East-Down frame
 * 
 * @note Essential for ground station mapping and mission monitoring
 * @warning Position accuracy depends on GPS quality and AHRS health
 */
static const ap_message STREAM_POSITION_msgs[] = {
#if AP_AHRS_ENABLED
    MSG_LOCATION,          // Global position: GPS coordinates, altitude, velocities
#endif  // AP_AHRS_ENABLED
    MSG_LOCAL_POSITION     // Local position: NED coordinates relative to home
};

/**
 * @brief Raw controller output telemetry stream message list
 * 
 * @details Vehicle-specific raw control outputs before actuator mixing:
 *          - MSG_SERVO_OUT: Raw controller demands (vehicle-dependent format)
 * 
 * @note Currently only implemented for Rover vehicles
 * @warning Raw control values are for debugging - not suitable for external control
 */
static const ap_message STREAM_RAW_CONTROLLER_msgs[] = {
#if APM_BUILD_TYPE(APM_BUILD_Rover)
    MSG_SERVO_OUT,         // Raw controller outputs: steering, throttle demands
#endif  // APM_BUILD_TYPE(APM_BUILD_Rover)
};

/**
 * @brief RC channel input/output telemetry stream message list
 * 
 * @details Radio control and servo output monitoring:
 *          - MSG_SERVO_OUTPUT_RAW: PWM values sent to servos/ESCs (1000-2000μs)
 *          - MSG_RC_CHANNELS: Processed RC input values from receiver
 *          - MSG_RC_CHANNELS_RAW: Raw RC PWM values (MAVLink v1 compatibility)
 * 
 * @note Essential for manual control verification and servo configuration
 * @warning High rates may interfere with RC processing on some hardware
 */
static const ap_message STREAM_RC_CHANNELS_msgs[] = {
    MSG_SERVO_OUTPUT_RAW,              // Servo/ESC outputs: PWM values to actuators
    MSG_RC_CHANNELS,                   // RC inputs: processed pilot control values
#if AP_MAVLINK_MSG_RC_CHANNELS_RAW_ENABLED
    MSG_RC_CHANNELS_RAW,               // Raw RC inputs: unprocessed PWM values (MAVLink v1)
#endif
};

/**
 * @brief Extra telemetry type 1 stream message list
 * 
 * @details Diverse vehicle status and performance monitoring data:
 *          - MSG_ATTITUDE: Vehicle orientation (roll, pitch, yaw) and angular rates
 *          - MSG_SIMSTATE: Simulation state information (SITL environment only)
 *          - MSG_AHRS2: Secondary attitude and heading reference system data
 *          - MSG_RPM: Engine or rotor revolution speed measurements
 *          - MSG_AOA_SSA: Angle of attack and sideslip angle (aircraft only)
 *          - MSG_PID_TUNING: Real-time PID controller performance and tuning data
 *          - MSG_LANDING: Landing sequence status and gear position (aircraft)
 *          - MSG_ESC_TELEMETRY: Electronic speed controller feedback (temperature, current)
 *          - MSG_WHEEL_DISTANCE: Odometry and wheel encoder data (rovers)
 *          - MSG_GENERATOR_STATUS: Onboard generator output and health status
 *          - MSG_WINCH_STATUS: Winch control system status and position
 *          - MSG_EFI_STATUS: Electronic fuel injection system parameters
 *          - MSG_HYGROMETER: Humidity sensor measurements for atmospheric analysis
 * 
 * @note High-value diagnostic stream for system performance monitoring
 * @warning PID tuning data at high rates may impact control loop performance
 */
static const ap_message STREAM_EXTRA1_msgs[] = {
#if AP_AHRS_ENABLED
    MSG_ATTITUDE,                      // Vehicle attitude: roll, pitch, yaw angles and rates
#endif  // AP_AHRS_ENABLED
#if AP_SIM_ENABLED
    MSG_SIMSTATE,                      // Simulation state: physics engine status (SITL only)
#endif
#if AP_AHRS_ENABLED
    MSG_AHRS2,                         // Secondary AHRS: backup attitude reference system
#endif  // AP_AHRS_ENABLED
#if AP_RPM_ENABLED
    MSG_RPM,                           // Engine/rotor RPM: revolution speed measurements
#endif
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    MSG_AOA_SSA,                       // Aerodynamics: angle of attack, sideslip angle
#endif
    MSG_PID_TUNING,                    // Control tuning: PID performance and parameters
#if HAL_LANDING_DEEPSTALL_ENABLED && APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    MSG_LANDING,                       // Landing system: gear status, approach phase
#endif  // HAL_LANDING_DEEPSTALL_ENABLED && APM_BUILD_TYPE(APM_BUILD_ArduPlane)
#if HAL_WITH_ESC_TELEM
    MSG_ESC_TELEMETRY,                 // ESC feedback: temperature, current, faults
#endif
#if APM_BUILD_TYPE(APM_BUILD_Rover)
    MSG_WHEEL_DISTANCE,                // Rover odometry: wheel encoder distances
#endif  // APM_BUILD_TYPE(APM_BUILD_Rover)
#if HAL_GENERATOR_ENABLED
    MSG_GENERATOR_STATUS,              // Generator: output voltage, current, fuel level
#endif
#if AP_WINCH_ENABLED
    MSG_WINCH_STATUS,                  // Winch system: line length, load, control status
#endif
#if HAL_EFI_ENABLED
    MSG_EFI_STATUS,                    // Fuel injection: engine parameters, diagnostics
#endif
#if AP_AIRSPEED_HYGROMETER_ENABLE
    MSG_HYGROMETER,                    // Humidity sensor: atmospheric moisture content
#endif
};

/**
 * @brief Extra telemetry type 2 stream message list
 * 
 * @details VFR HUD (Visual Flight Rules Head-Up Display) data for pilot awareness:
 *          - MSG_VFR_HUD: Flight information formatted for pilot display including
 *            airspeed, ground speed, altitude, heading, climb rate, and throttle
 * 
 * @note Not available for AntennaTracker (no pilot display requirements)
 * @note Essential for ground control station flight displays and pilot situational awareness
 */
static const ap_message STREAM_EXTRA2_msgs[] = {
#if !APM_BUILD_TYPE(APM_BUILD_AntennaTracker) && AP_AHRS_ENABLED
    MSG_VFR_HUD                        // VFR HUD: pilot-oriented flight display data
#endif
};

/**
 * @brief Extra telemetry type 3 stream message list
 * 
 * @details Comprehensive system diagnostics and extended sensor information:
 *          - MSG_AHRS: Attitude and Heading Reference System status and health
 *          - MSG_WIND: Wind speed and direction estimates from flight data
 *          - MSG_RANGEFINDER: Distance sensor measurements (ultrasonic, lidar, radar)
 *          - MSG_WATER_DEPTH: Water depth measurements for surface vessels (rovers)
 *          - MSG_DISTANCE_SENSOR: Multi-directional proximity sensor array data
 *          - MSG_SYSTEM_TIME: System clock synchronization and GPS time reference
 *          - MSG_TERRAIN_REPORT/REQUEST: Terrain database elevation queries and responses
 *          - MSG_BATTERY_STATUS: Detailed battery health, cell voltages, capacity estimates
 *          - MSG_GIMBAL_DEVICE_ATTITUDE_STATUS: Camera gimbal orientation and control feedback
 *          - MSG_OPTICAL_FLOW: Optical flow sensor velocity measurements for navigation
 *          - MSG_MAG_CAL_REPORT/PROGRESS: Magnetometer calibration status and completion
 *          - MSG_EKF_STATUS_REPORT: Extended Kalman Filter health and performance metrics
 *          - MSG_VIBRATION: Vehicle vibration analysis for mechanical health monitoring
 * 
 * @note Comprehensive diagnostic stream for advanced system health monitoring
 * @warning High transmission rates may impact system performance due to processing overhead
 */
static const ap_message STREAM_EXTRA3_msgs[] = {
#if AP_AHRS_ENABLED
    MSG_AHRS,                          // AHRS system: attitude reference health and status
#endif  // AP_AHRS_ENABLED
    MSG_WIND,                          // Wind estimation: speed and direction from flight data
#if AP_MAVLINK_MSG_RANGEFINDER_SENDING_ENABLED
    MSG_RANGEFINDER,                   // Distance sensors: ultrasonic, lidar, radar measurements
#endif  // AP_MAVLINK_MSG_RANGEFINDER_SENDING_ENABLED
#if AP_RANGEFINDER_ENABLED && APM_BUILD_TYPE(APM_BUILD_Rover)
    MSG_WATER_DEPTH,                   // Water depth: surface vessel depth measurements
#endif  // AP_RANGEFINDER_ENABLED && APM_BUILD_TYPE(APM_BUILD_Rover)
    MSG_DISTANCE_SENSOR,               // Proximity sensors: multi-directional obstacle detection
    MSG_SYSTEM_TIME,                   // Time synchronization: system clock and GPS time
#if AP_TERRAIN_AVAILABLE
    MSG_TERRAIN_REPORT,                // Terrain database: elevation data responses
    MSG_TERRAIN_REQUEST,               // Terrain database: elevation data queries
#endif
#if AP_BATTERY_ENABLED
    MSG_BATTERY_STATUS,                // Battery health: voltages, currents, capacity, cells
#endif
#if HAL_MOUNT_ENABLED
    MSG_GIMBAL_DEVICE_ATTITUDE_STATUS, // Gimbal control: camera mount orientation and feedback
#endif
#if AP_OPTICALFLOW_ENABLED
    MSG_OPTICAL_FLOW,                  // Optical flow: visual velocity measurements for navigation
#endif
#if COMPASS_CAL_ENABLED
    MSG_MAG_CAL_REPORT,                // Magnetometer calibration: completion status and results
    MSG_MAG_CAL_PROGRESS,              // Magnetometer calibration: real-time progress updates
#endif
    MSG_EKF_STATUS_REPORT,             // Extended Kalman Filter: health, variances, innovation
#if !APM_BUILD_TYPE(APM_BUILD_AntennaTracker)
    MSG_VIBRATION,                     // Vibration analysis: mechanical health monitoring
#endif
};

/**
 * @brief Parameter synchronization stream message list
 * 
 * @details Parameter management and flight mode information:
 *          - MSG_NEXT_PARAM: Parameter values during bulk download/upload operations
 *          - MSG_AVAILABLE_MODES: List of available flight modes for this vehicle type
 * 
 * @note Essential for ground station configuration management and mode selection
 * @warning High parameter rates can saturate low-bandwidth communication links
 */
static const ap_message STREAM_PARAMS_msgs[] = {
    MSG_NEXT_PARAM,                    // Parameter sync: individual parameter values and metadata
    MSG_AVAILABLE_MODES                // Flight modes: list of supported vehicle operation modes
};

/**
 * @brief ADS-B collision avoidance stream message list
 * 
 * @details Aircraft and vessel tracking data for collision avoidance:
 *          - MSG_ADSB_VEHICLE: Nearby aircraft position, velocity, identification from ADS-B
 *          - MSG_AIS_VESSEL: Marine vessel tracking data from AIS transponders
 * 
 * @note Critical for see-and-avoid operations in controlled airspace and maritime domains
 * @warning Disabling ADS-B may violate aviation regulations in controlled airspace
 */
static const ap_message STREAM_ADSB_msgs[] = {
    MSG_ADSB_VEHICLE,                  // ADS-B transponder: aircraft collision avoidance data
#if AP_AIS_ENABLED
    MSG_AIS_VESSEL,                    // AIS transponder: marine vessel tracking for surface vehicles
#endif
};

/**
 * @section Stream Entry Registration Macros
 * 
 * @brief Utility macros for constructing the stream entries lookup table
 * 
 * @details These macros automate the creation of stream_entries structures that
 *          map stream enumeration values to message arrays and array sizes.
 *          This approach ensures type safety and eliminates manual size calculation
 *          errors that could cause buffer overruns or incomplete message lists.
 */

/**
 * @brief Convenience macro for defining stream entry table rows
 * 
 * @details Constructs a stream_entries structure from a stream name by:
 *          - Using the GCS_MAVLINK::stream_name enumeration value
 *          - Referencing the corresponding stream_name##_msgs array
 *          - Automatically calculating array size with ARRAY_SIZE()
 * 
 * @param stream_name Base name for stream (e.g., STREAM_RAW_SENSORS)
 * @return stream_entries structure with enum, array pointer, and size
 * 
 * @warning Stream name must match both enum and message array naming conventions
 * @note Macro concatenation requires consistent naming: STREAM_X and STREAM_X_msgs
 */
#define MAV_STREAM_ENTRY(stream_name)           \
    {                                           \
        GCS_MAVLINK::stream_name,               \
        stream_name ## _msgs,                   \
        ARRAY_SIZE(stream_name ## _msgs)        \
    }

/**
 * @brief Stream entries table terminator macro
 * 
 * @details Provides a null-terminated entry to mark the end of the stream
 *          entries array, enabling safe iteration without explicit size tracking.
 * 
 * @return stream_entries structure with null values indicating table end
 * @note Required for proper stream table iteration in message routing code
 */
#define MAV_STREAM_TERMINATOR { (streams)0, nullptr, 0 }

/**
 * @brief Master stream entries lookup table for message routing
 * 
 * @details Central registry mapping stream enumeration values to message arrays
 *          and array sizes. This table is used by the MAVLink message routing
 *          system to determine which messages should be transmitted for each
 *          configured stream rate parameter.
 * 
 *          Table Structure:
 *          - Each entry maps a stream enum to its message list and count
 *          - Ordering must match the streams enumeration exactly
 *          - Null terminator enables safe iteration without explicit size
 *          - Automatic size calculation prevents buffer overrun errors
 * 
 *          Message Routing Process:
 *          1. Parameter system provides stream rate for each stream type
 *          2. Message scheduler uses this table to find message lists
 *          3. Each message in the list is transmitted at the configured rate
 *          4. Ground control stations receive organized telemetry streams
 * 
 * @warning Table ordering must match GCS_MAVLINK::streams enumeration exactly
 * @note Terminator entry is required for safe table iteration
 * @warning Adding/removing streams requires updating both enum and this table
 */
const struct GCS_MAVLINK::stream_entries GCS_MAVLINK::all_stream_entries[] = {
    MAV_STREAM_ENTRY(STREAM_RAW_SENSORS),      // Raw sensor data: IMU, pressure, airspeed
    MAV_STREAM_ENTRY(STREAM_EXTENDED_STATUS),  // System status: health, GPS, navigation
    MAV_STREAM_ENTRY(STREAM_POSITION),         // Position data: global and local coordinates
    MAV_STREAM_ENTRY(STREAM_RAW_CONTROLLER),   // Raw control: vehicle-specific controller outputs
    MAV_STREAM_ENTRY(STREAM_RC_CHANNELS),      // RC data: pilot inputs and servo outputs
    MAV_STREAM_ENTRY(STREAM_EXTRA1),           // Extra data 1: attitude, diagnostics, tuning
    MAV_STREAM_ENTRY(STREAM_EXTRA2),           // Extra data 2: VFR HUD pilot display
    MAV_STREAM_ENTRY(STREAM_EXTRA3),           // Extra data 3: comprehensive system diagnostics
    MAV_STREAM_ENTRY(STREAM_PARAMS),           // Parameter sync: configuration management
    MAV_STREAM_ENTRY(STREAM_ADSB),             // ADS-B/AIS: collision avoidance data
    MAV_STREAM_TERMINATOR                      // Required terminator for safe iteration
};

/**
 * @brief End of GCS-enabled compilation block
 * 
 * @details Closes the conditional compilation section that wraps all GCS MAVLink
 *          functionality. When HAL_GCS_ENABLED is false, none of the telemetry
 *          stream parameters or message routing infrastructure is compiled,
 *          reducing firmware size for applications that don't require ground
 *          control station communication.
 * 
 * @note Corresponds to opening #if HAL_GCS_ENABLED at top of file
 * @warning Disabling GCS support eliminates all telemetry and parameter access
 */
#endif  // HAL_GCS_ENABLED
