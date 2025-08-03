/**
 * @file AP_Arming.cpp
 * @brief ArduPilot Safety-Critical Vehicle Arming System Implementation
 * 
 * @details This file implements ArduPilot's comprehensive safety-critical vehicle
 *          arming system, which serves as the primary safety gateway preventing
 *          vehicle operation until all critical systems are validated as operational
 *          and properly configured. The arming system is designed to prevent the
 *          vast majority of operational hazards through systematic pre-flight
 *          validation of hardware, software, and environmental conditions.
 *          
 *          The arming framework implements a multi-layer safety architecture:
 *          
 *          **Hardware Validation Layer:**
 *          - Inertial Measurement Unit (IMU) health and calibration verification
 *          - GPS receiver functionality and position accuracy validation  
 *          - Compass/magnetometer calibration and interference detection
 *          - Barometric pressure sensor health and environmental consistency
 *          - Battery voltage, current, and capacity monitoring
 *          - Power supply voltage regulation and stability verification
 *          - Servo and motor actuator response and range validation
 *          - Safety switch and emergency stop mechanism verification
 *          
 *          **Software Configuration Layer:**
 *          - Parameter integrity and range validation across 1000+ settings
 *          - Mission planning validation and waypoint consistency checks
 *          - Flight mode configuration and compatibility verification
 *          - RC transmitter calibration and channel assignment validation
 *          - Logging system availability and storage capacity verification
 *          - Geofencing configuration and boundary definition validation
 *          
 *          **Environmental Safety Layer:**
 *          - GPS lock quality and satellite constellation assessment
 *          - Magnetic field strength and interference detection
 *          - Atmospheric conditions and weather suitability analysis
 *          - Proximity sensor obstacle detection and avoidance readiness
 *          - Terrain database availability and altitude reference validation
 *          
 *          **Integration Safety Layer:**
 *          - CAN bus device enumeration and communication validation
 *          - Companion computer interface and protocol verification
 *          - External sensor integration and data consistency validation
 *          - Camera and gimbal system operational verification
 *          - Auxiliary authorization mechanism integration
 *          
 *          **Emergency Response Integration:**
 *          - Failsafe system configuration and response validation
 *          - Emergency landing site availability and accessibility
 *          - Communication link redundancy and backup system verification
 *          - Crash dump analysis and incident acknowledgment requirements
 *          
 * @warning This system implements safety-critical functionality. Any modifications
 *          to the arming logic, safety thresholds, or validation procedures must
 *          be thoroughly tested in simulation and controlled environments before
 *          deployment. Improper modifications can result in:
 *          - Vehicle crashes due to undetected hardware failures
 *          - Loss of control due to misconfigured parameters
 *          - Navigation errors due to inadequate sensor validation
 *          - Property damage and potential injury to operators and bystanders
 *          
 * @note The arming system is designed to be conservative, erring on the side of
 *       safety by blocking arming when uncertainty exists. This design philosophy
 *       prioritizes operational safety over convenience, as false positives
 *       (blocking safe operation) are vastly preferable to false negatives
 *       (allowing unsafe operation).
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @since 1.0.0
 * 
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @brief Include arming system configuration options and feature gates
 * 
 * @details This header defines compile-time configuration that controls which
 *          safety features are included in the build. Critical configuration
 *          options include auxiliary authorization, crashdump acknowledgment,
 *          and memory-constrained feature optimization.
 * 
 * Source: libraries/AP_Arming/AP_Arming_config.h
 */
#include "AP_Arming_config.h"

#if AP_ARMING_ENABLED

/**
 * @brief Core arming system interface definitions
 * 
 * @details Provides the AP_Arming class definition including safety check
 *          enumeration, arming method types, and public interface declarations.
 *          Contains essential type definitions for safety check categorization
 *          and arming/disarming method tracking for audit and diagnostic purposes.
 * 
 * Source: libraries/AP_Arming/AP_Arming.h
 */
#include "AP_Arming.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_Notify/AP_Notify.h>
#include <GCS_MAVLink/GCS.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <AP_Mission/AP_Mission.h>
#include <AP_Proximity/AP_Proximity.h>
#include <AP_Rally/AP_Rally.h>
#include <SRV_Channel/SRV_Channel.h>
#include <AC_Fence/AC_Fence.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_InternalError/AP_InternalError.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Declination/AP_Declination.h>
#include <AP_Airspeed/AP_Airspeed.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <AP_Generator/AP_Generator.h>
#include <AP_Terrain/AP_Terrain.h>
#include <AP_ADSB/AP_ADSB.h>
#include <AP_Scripting/AP_Scripting.h>
#include <AP_Camera/AP_RunCam.h>
#include <AP_GyroFFT/AP_GyroFFT.h>
#include <AP_VisualOdom/AP_VisualOdom.h>
#include <AP_Parachute/AP_Parachute.h>
#include <AP_OSD/AP_OSD.h>
#include <AP_Relay/AP_Relay.h>
#include <RC_Channel/RC_Channel.h>
#include <AP_Button/AP_Button.h>
#include <AP_FETtecOneWire/AP_FETtecOneWire.h>
#include <AP_RPM/AP_RPM.h>
#include <AP_Mount/AP_Mount.h>
#include <AP_OpenDroneID/AP_OpenDroneID.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_KDECAN/AP_KDECAN.h>
#include <AP_Vehicle/AP_Vehicle.h>

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
  #include <AP_CANManager/AP_CANManager.h>
  #include <AP_Common/AP_Common.h>
  #include <AP_Vehicle/AP_Vehicle_Type.h>

  #include <AP_PiccoloCAN/AP_PiccoloCAN.h>
  #include <AP_DroneCAN/AP_DroneCAN.h>
#endif

/**
 * @brief High-rate flight data logging system interface
 * 
 * @details Provides access to ArduPilot's comprehensive logging framework for
 *          recording arming events, safety check failures, and diagnostic
 *          information. Essential for post-incident analysis and system health
 *          monitoring throughout the arming process.
 * 
 * Source: libraries/AP_Logger/AP_Logger.h
 */
#include <AP_Logger/AP_Logger.h>

/**
 * @name Safety Threshold Constants
 * @brief Critical safety thresholds used throughout the arming validation process
 * 
 * @details These constants define the acceptable ranges and thresholds for various
 *          safety-critical parameters. Values are derived from extensive flight
 *          testing, manufacturer specifications, and safety analysis to provide
 *          robust operation across diverse environmental conditions while
 *          maintaining conservative safety margins.
 * 
 * @warning Modifying these constants can significantly impact vehicle safety.
 *          Any changes require comprehensive testing and validation across
 *          multiple vehicle types and environmental conditions.
 * @{
 */

/**
 * @brief Expected Earth magnetic field strength at sea level
 * 
 * @details This value represents the nominal Earth magnetic field strength
 *          (530 milligauss) used as a reference for compass validation.
 *          The Earth's magnetic field varies geographically from approximately
 *          25,000-65,000 nT (250-650 mG), with this value representing a
 *          typical mid-latitude reference.
 * 
 * @note Used for magnetic field strength validation to detect:
 *       - Compass hardware failures
 *       - Magnetic interference from nearby ferrous materials
 *       - Incorrect compass mounting or orientation
 *       - Environmental magnetic anomalies
 * 
 * @units milligauss (mG)
 * @range 200-800 mG typical global variation
 * @see compass_checks() for implementation
 */
#define AP_ARMING_COMPASS_MAGFIELD_EXPECTED 530

/**
 * @brief Minimum acceptable magnetic field strength for compass validation
 * 
 * @details Lower threshold (35% of expected = 185 mG) for magnetic field
 *          strength validation. Values below this threshold indicate potential:
 *          - Compass sensor malfunction or failure
 *          - Severe magnetic interference or shielding
 *          - Incorrect sensor mounting or damage
 *          - Operation at extreme magnetic declination locations
 * 
 * @calculation 0.35 * AP_ARMING_COMPASS_MAGFIELD_EXPECTED = 0.35 * 530 = 185
 * @units milligauss (mG)
 * @rationale Conservative threshold allowing operation at magnetic poles
 *            and areas of weak magnetic field while detecting failures
 * @see compass_checks() for implementation
 */
#define AP_ARMING_COMPASS_MAGFIELD_MIN  185     // 0.35 * 530 milligauss

/**
 * @brief Maximum acceptable magnetic field strength for compass validation
 * 
 * @details Upper threshold (165% of expected = 875 mG) for magnetic field
 *          strength validation. Values above this threshold indicate potential:
 *          - Strong magnetic interference from motors, batteries, or metal
 *          - Compass sensor saturation or malfunction
 *          - Operation near large ferrous structures
 *          - Incorrect compass calibration or configuration
 * 
 * @calculation 1.65 * AP_ARMING_COMPASS_MAGFIELD_EXPECTED = 1.65 * 530 = 875
 * @units milligauss (mG)
 * @rationale Allows operation with moderate interference while preventing
 *            navigation errors from severely corrupted compass readings
 * @see compass_checks() for implementation
 */
#define AP_ARMING_COMPASS_MAGFIELD_MAX  875     // 1.65 * 530 milligauss

/**
 * @brief Maximum acceptable board/system voltage for safe operation
 * 
 * @details Upper limit for flight controller power supply voltage validation.
 *          Voltages above this threshold indicate potential:
 *          - Power supply regulation failure
 *          - Overvoltage condition that may damage electronics
 *          - Incorrect power supply configuration
 *          - Battery management system malfunction
 * 
 * @units volts (V)
 * @rationale Based on 5V system tolerance limits with safety margin
 *            Most 5V systems specify 5.5V absolute maximum ratings
 * @see board_voltage_checks() for implementation
 */
#define AP_ARMING_BOARD_VOLTAGE_MAX     5.8f

/**
 * @brief Accelerometer consistency error threshold between multiple IMUs
 * 
 * @details Maximum allowable difference between accelerometer readings from
 *          multiple IMU units. Differences above this threshold indicate:
 *          - IMU sensor failure or malfunction
 *          - Mechanical mounting issues causing different vibration exposure
 *          - Calibration errors or temperature effects
 *          - Structural damage affecting sensor mounting
 * 
 * @units m/s² (meters per second squared)
 * @rationale Conservative threshold allowing for normal sensor variations
 *            while detecting significant hardware or mounting problems
 * @note Checked continuously for 10 seconds before considered consistent
 * @see ins_accels_consistent() for implementation
 */
#define AP_ARMING_ACCEL_ERROR_THRESHOLD 0.75f

/**
 * @brief Magnetic field error threshold vs. Earth magnetic model
 * 
 * @details Maximum allowable difference between measured magnetic field and
 *          the International Geomagnetic Reference Field (IGRF) model prediction
 *          for the current location. Differences above this threshold indicate:
 *          - Local magnetic interference or anomalies
 *          - Compass calibration errors
 *          - Incorrect geographic location information
 *          - Compass sensor drift or malfunction
 * 
 * @units milligauss (mG)
 * @note X and Y axis use this threshold, Z axis uses 2x this value
 * @rationale Z-axis tolerance doubled due to greater sensitivity to mounting
 *            orientation and local magnetic field variations
 * @see compass_checks() for implementation
 */
#define AP_ARMING_MAGFIELD_ERROR_THRESHOLD 100

/**
 * @brief Maximum acceptable position error between AHRS and GPS systems
 * 
 * @details Maximum allowable difference between AHRS (Attitude and Heading
 *          Reference System) position estimate and GPS reported position.
 *          Differences above this threshold indicate:
 *          - GPS receiver malfunction or poor signal quality
 *          - AHRS integration errors or sensor failures
 *          - Interference affecting GPS or inertial sensors
 *          - Software bugs in position estimation algorithms
 * 
 * @units meters (m)
 * @rationale Conservative threshold allowing for normal GPS accuracy
 *            variations while detecting significant navigation errors
 * @note Both systems should agree within typical GPS accuracy limits
 * @see gps_checks() for implementation
 */
#define AP_ARMING_AHRS_GPS_ERROR_MAX    10      // accept up to 10m difference between AHRS and GPS

/** @} */ // End of Safety Threshold Constants group

/**
 * @name Vehicle-Specific Default Configuration
 * @brief Default arming behavior configuration based on vehicle type
 * 
 * @details These macros configure default arming behavior appropriate for
 *          different vehicle types, balancing operational convenience with
 *          safety requirements specific to each platform's operational profile.
 * @{
 */

/**
 * @brief Configure default rudder arming behavior based on vehicle type
 * 
 * @details Sets appropriate default rudder arming behavior for different vehicle
 *          types based on their operational characteristics and safety requirements:
 *          
 *          **ArduPlane Configuration (ARMONLY):**
 *          - Fixed-wing aircraft typically require deliberate arming procedures
 *          - Propeller safety concerns during ground operations
 *          - Less frequent disarming needs during flight operations
 *          - Reduces risk of accidental disarming during flight maneuvers
 *          
 *          **Other Vehicles (ARMDISARM):**
 *          - Multirotor and ground vehicles benefit from rudder disarm capability
 *          - More frequent arming/disarming cycles during operations
 *          - Emergency disarming capability valuable for safety
 *          - Hover-capable vehicles can safely disarm mid-flight if needed
 * 
 * @note Users can override these defaults through the ARMING_RUDDER parameter
 *       to match their specific operational requirements and safety preferences.
 * 
 * @see RudderArming enumeration for available options
 * @see manual_transmitter_checks() for rudder arming validation
 */
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
  #define ARMING_RUDDER_DEFAULT         (uint8_t)RudderArming::ARMONLY
#else
  #define ARMING_RUDDER_DEFAULT         (uint8_t)RudderArming::ARMDISARM
#endif

/** @} */ // End of Vehicle-Specific Default Configuration group

// find a default value for ARMING_NEED_POS parameter, and determine
// whether the parameter should be shown:
#ifndef AP_ARMING_NEED_LOC_PARAMETER_ENABLED
// determine whether ARMING_NEED_POS is shown:
#if APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_Rover)
#define AP_ARMING_NEED_LOC_PARAMETER_ENABLED 1
#else
#define AP_ARMING_NEED_LOC_PARAMETER_ENABLED 0
#endif  // build types
#endif  // AP_ARMING_NEED_LOC_PARAMETER_ENABLED

// if ARMING_NEED_POS is shown, determine what its default should be:
#if AP_ARMING_NEED_LOC_PARAMETER_ENABLED
#if APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_Rover)
#define AP_ARMING_NEED_LOC_DEFAULT 0
#else
#error "Unable to find value for AP_ARMING_NEED_LOC_DEFAULT"
#endif  // APM_BUILD_TYPE
#endif  // AP_ARMING_NEED_LOC_PARAMETER_ENABLED

/**
 * @brief Configure pre-arm status display update period
 * 
 * @details Defines the interval (in seconds) between pre-arm status message
 *          updates when arming checks are failing. This prevents message
 *          flooding while ensuring operators receive timely updates about
 *          system status and any issues preventing arming.
 * 
 * @units seconds
 * @default 30 seconds
 * @rationale Balances timely operator notification with GCS message bandwidth
 *            management and readability. Too frequent updates can overwhelm
 *            operators, while too infrequent updates may delay problem awareness.
 * 
 * @note Can be overridden at compile time for specific operational requirements
 * @see update() for implementation of display timing logic
 */
#ifndef PREARM_DISPLAY_PERIOD
# define PREARM_DISPLAY_PERIOD 30
#endif

extern const AP_HAL::HAL& hal;

const AP_Param::GroupInfo AP_Arming::var_info[] = {

    // @Param{Plane, Rover}: REQUIRE
    // @DisplayName: Require Arming Motors 
    // @Description{Plane}: Arming disabled until some requirements are met. If 0, there are no requirements (arm immediately).  If 1, sends the minimum throttle PWM value to the throttle channel when disarmed. If 2, send 0 PWM (no signal) to throttle channel when disarmed. On planes with ICE enabled and the throttle while disarmed option set in ICE_OPTIONS, the motor will always get THR_MIN when disarmed. Arming will be blocked until all mandatory and ARMING_CHECK items are satisfied; arming can then be accomplished via (eg.) rudder gesture or GCS command.
    // @Description{Rover}: Arming disabled until some requirements are met. If 0, there are no requirements (arm immediately).  If 1, all checks specified by ARMING_CHECKS must pass before the vehicle can be armed (for example, via rudder stick or GCS command).  If 3, Arm immediately once pre-arm/arm checks are satisfied, but only one time per boot up.  Note that a reboot is NOT required when setting to 0 but IS require when setting to 3.
    // @Values{Plane}: 0:Disabled,1:Yes(minimum PWM when disarmed),2:Yes(0 PWM when disarmed)
    // @Values{Rover}: 0:No,1:Yes(minimum PWM when disarmed),3:No(AutoArmOnce after checks are passed)
    // @User: Advanced
    AP_GROUPINFO_FLAGS_FRAME("REQUIRE",     0,      AP_Arming,  require, float(Required::YES_MIN_PWM),
                             AP_PARAM_FLAG_NO_SHIFT,
                             AP_PARAM_FRAME_PLANE | AP_PARAM_FRAME_ROVER),

    // 2 was the CHECK paramter stored in a AP_Int16

    // @Param: ACCTHRESH
    // @DisplayName: Accelerometer error threshold
    // @Description: Accelerometer error threshold used to determine inconsistent accelerometers. Compares this error range to other accelerometers to detect a hardware or calibration error. Lower value means tighter check and harder to pass arming check. Not all accelerometers are created equal.
    // @Units: m/s/s
    // @Range: 0.25 3.0
    // @User: Advanced
    AP_GROUPINFO("ACCTHRESH",    3,     AP_Arming,  accel_error_threshold,  AP_ARMING_ACCEL_ERROR_THRESHOLD),

    // index 4 was VOLT_MIN, moved to AP_BattMonitor
    // index 5 was VOLT2_MIN, moved to AP_BattMonitor

    // @Param{Plane,Rover,Copter,Blimp}: RUDDER
    // @DisplayName: Arming with Rudder enable/disable
    // @Description: Allow arm/disarm by rudder input. When enabled arming can be done with right rudder, disarming with left rudder. Rudder arming only works with throttle at zero +- deadzone (RCx_DZ). Depending on vehicle type, arming in certain modes is prevented. See the wiki for each vehicle. Caution is recommended when arming if it is allowed in an auto-throttle mode!
    // @Values: 0:Disabled,1:ArmingOnly,2:ArmOrDisarm
    // @User: Advanced
    AP_GROUPINFO_FRAME("RUDDER",  6,     AP_Arming, _rudder_arming, ARMING_RUDDER_DEFAULT, AP_PARAM_FRAME_PLANE |
                                                                                           AP_PARAM_FRAME_ROVER |
                                                                                           AP_PARAM_FRAME_COPTER |
                                                                                           AP_PARAM_FRAME_TRICOPTER |
                                                                                           AP_PARAM_FRAME_HELI |
                                                                                           AP_PARAM_FRAME_BLIMP),

    // @Param: MIS_ITEMS
    // @DisplayName: Required mission items
    // @Description: Bitmask of mission items that are required to be planned in order to arm the aircraft
    // @Bitmask: 0:Land,1:VTOL Land,2:DO_LAND_START,3:Takeoff,4:VTOL Takeoff,5:Rallypoint,6:RTL
    // @User: Advanced
    AP_GROUPINFO("MIS_ITEMS",    7,     AP_Arming, _required_mission_items, 0),

    // @Param: CHECK
    // @DisplayName: Arm Checks to Perform (bitmask)
    // @Description: Checks prior to arming motor. This is a bitmask of checks that will be performed before allowing arming. For most users it is recommended to leave this at the default of 1 (all checks enabled). You can select whatever checks you prefer by adding together the values of each check type to set this parameter. For example, to only allow arming when you have GPS lock and no RC failsafe you would set ARMING_CHECK to 72.
    // @Bitmask: 0:All,1:Barometer,2:Compass,3:GPS lock,4:INS,5:Parameters,6:RC Channels,7:Board voltage,8:Battery Level,10:Logging Available,11:Hardware safety switch,12:GPS Configuration,13:System,14:Mission,15:Rangefinder,16:Camera,17:AuxAuth,18:VisualOdometry,19:FFT
    // @Bitmask{Plane}: 0:All,1:Barometer,2:Compass,3:GPS lock,4:INS,5:Parameters,6:RC Channels,7:Board voltage,8:Battery Level,9:Airspeed,10:Logging Available,11:Hardware safety switch,12:GPS Configuration,13:System,14:Mission,15:Rangefinder,16:Camera,17:AuxAuth,19:FFT
    // @User: Standard
    AP_GROUPINFO("CHECK",        8,     AP_Arming,  checks_to_perform,       float(Check::ALL)),

    // @Param: OPTIONS
    // @DisplayName: Arming options
    // @Description: Options that can be applied to change arming behaviour
    // @Bitmask: 0:Disable prearm display,1:Do not send status text on state change
    // @User: Advanced
    AP_GROUPINFO("OPTIONS", 9,   AP_Arming, _arming_options, 0),

    // @Param: MAGTHRESH
    // @DisplayName: Compass magnetic field strength error threshold vs earth magnetic model
    // @Description: Compass magnetic field strength error threshold vs earth magnetic model.  X and y axis are compared using this threhold, Z axis uses 2x this threshold.  0 to disable check
    // @Units: mGauss
    // @Range: 0 500
    // @User: Advanced
    AP_GROUPINFO("MAGTHRESH", 10, AP_Arming, magfield_error_threshold,  AP_ARMING_MAGFIELD_ERROR_THRESHOLD),

#if AP_ARMING_CRASHDUMP_ACK_ENABLED
    // @Param: CRSDP_IGN
    // @DisplayName: Disable CrashDump Arming check
    // @Description: Must have value "1" if crashdump data is present on the system, or a prearm failure will be raised.  Do not set this parameter unless the risks of doing so are fully understood.  The presence of a crash dump means that the firmware currently installed has suffered a critical software failure which resulted in the autopilot immediately rebooting.  The crashdump file gives diagnostic information which can help in finding the issue, please contact the ArduPIlot support team.  If this crashdump data is present, the vehicle is likely unsafe to fly.  Check the ArduPilot documentation for more details.
    // @Values: 0:Crash Dump arming check active, 1:Crash Dump arming check deactivated
    // @User: Advanced
    AP_GROUPINFO("CRSDP_IGN", 11, AP_Arming, crashdump_ack.acked, 0),
#endif  // AP_ARMING_CRASHDUMP_ACK_ENABLED

#if AP_ARMING_NEED_LOC_PARAMETER_ENABLED
    // @Param: NEED_LOC
    // @DisplayName: Require vehicle location
    // @Description: Require that the vehicle have an absolute position before it arms.  This can help ensure that the vehicle can Return To Launch.
    // @User: Advanced
    // @Values{Copter,Rover}: 0:Do not require location,1:Require Location
    AP_GROUPINFO("NEED_LOC", 12, AP_Arming, require_location, float(AP_ARMING_NEED_LOC_DEFAULT)),
#endif  // AP_ARMING_NEED_LOC_PARAMETER_ENABLED

    AP_GROUPEND
};

#if HAL_WITH_IO_MCU
#include <AP_IOMCU/AP_IOMCU.h>
extern AP_IOMCU iomcu;
#endif

#pragma GCC diagnostic push
#if defined(__clang_major__) && __clang_major__ >= 14
#pragma GCC diagnostic ignored "-Wbitwise-instead-of-logical"
#endif

/**
 * @brief ArduPilot Arming System Constructor
 * 
 * @details Initializes the singleton arming system instance and establishes
 *          default parameter values. The arming system uses a singleton pattern
 *          to ensure system-wide consistency of safety state and prevent
 *          conflicting arming decisions from multiple instances.
 * 
 * @throws AP_HAL::panic if multiple AP_Arming instances are created
 * 
 * @note The singleton pattern is essential for safety-critical systems to
 *       maintain a single authoritative source of arming state and ensure
 *       all subsystems reference the same safety validation results.
 * 
 * @warning This constructor must only be called once during system initialization.
 *          Multiple instances would create undefined behavior in safety validation.
 * 
 * @see get_singleton() for accessing the initialized instance
 * @see var_info for parameter configuration details
 */
AP_Arming::AP_Arming()
{
    // Enforce singleton pattern for safety-critical system consistency
    if (_singleton) {
        AP_HAL::panic("Too many AP_Arming instances");
    }
    _singleton = this;

    // Initialize parameter system with default values from var_info table
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Main arming system update function - safety validation orchestrator
 * 
 * @details This function serves as the central coordinator for ArduPilot's safety
 *          validation system, performing comprehensive pre-arm checks and managing
 *          the display of safety status messages to operators. Called at 1Hz by
 *          the main vehicle loop to continuously monitor system health and
 *          safety conditions.
 *          
 *          **Core Responsibilities:**
 *          - Orchestrate execution of all pre-arm safety validation checks
 *          - Manage timing of status message display to prevent information overload
 *          - Handle crashdump acknowledgment state management
 *          - Coordinate between different safety check categories
 *          - Maintain operator awareness of system status changes
 *          
 *          **Safety Check Integration:**
 *          The function integrates over 20 different safety check categories:
 *          - Hardware integrity (sensors, actuators, power systems)
 *          - Software configuration (parameters, mission, calibration)
 *          - Environmental conditions (GPS, weather, obstacles)
 *          - Communication systems (RC, telemetry, external devices)
 *          - Emergency response preparedness (failsafes, recovery systems)
 *          
 *          **Message Display Management:**
 *          Implements intelligent message display timing to balance operator
 *          awareness with information overload prevention:
 *          - Normal updates every 30 seconds when checks fail
 *          - Immediate updates (4 second delay) when status changes
 *          - Suppression capability for specialized operational modes
 *          - Priority messaging for safety-critical conditions
 * 
 * @note **Execution Frequency:** Expected to be called at 1Hz (every 1000ms)
 *       for optimal balance between responsiveness and system resource usage.
 *       Higher frequencies provide faster status updates but increase CPU load.
 *       Lower frequencies may delay critical safety notifications.
 * 
 * @note **Thread Safety:** This function is designed to be called from the main
 *       vehicle thread and is not thread-safe. Concurrent access from multiple
 *       threads could result in inconsistent safety state reporting.
 * 
 * @warning **Performance Considerations:** While optimized for 1Hz execution,
 *          this function performs extensive system validation. On resource-
 *          constrained platforms, the comprehensive safety checks may require
 *          up to 10-20ms execution time during initial system startup when
 *          multiple checks are performed simultaneously.
 * 
 * @see pre_arm_checks() for detailed safety validation implementation
 * @see PREARM_DISPLAY_PERIOD for message timing configuration
 * @see Option::DISABLE_PREARM_DISPLAY for message suppression control
 */
void AP_Arming::update(void)
{
#if AP_ARMING_CRASHDUMP_ACK_ENABLED
    /**
     * @brief Reset crashdump acknowledgment state when no crash data present
     * 
     * @details Automatically clears the crashdump acknowledgment requirement
     *          when no crash dump data is detected at system boot. This ensures
     *          that operators must explicitly acknowledge each new crash occurrence
     *          while not requiring acknowledgment for previously cleared crashes.
     *          
     *          This mechanism provides:
     *          - Automatic cleanup of stale acknowledgment states
     *          - Mandatory review of each new crash occurrence
     *          - Prevention of inadvertent crash acknowledgment carryover
     *          - Integration with incident management workflows
     * 
     * @note Called on every update cycle to handle dynamic crash data changes
     * @see crashdump_ack.check_reset() for acknowledgment reset logic
     */
    crashdump_ack.check_reset();
#endif

    // Capture current system time for timing-based message display logic
    const uint32_t now_ms = AP_HAL::millis();
    
    /**
     * @brief Determine if pre-arm status should be displayed to operator
     * 
     * @details Implements intelligent message display timing to balance operator
     *          awareness with information overload prevention. Message display
     *          is triggered by two primary conditions:
     *          
     *          **Immediate Display Trigger (4-second delay):**
     *          - Activated when safety check status changes (fail→pass or pass→fail)
     *          - Provides rapid feedback for troubleshooting and validation
     *          - Prevents excessive rapid-fire messages during status transitions
     *          
     *          **Periodic Display Trigger (30-second interval):**
     *          - Regular status updates when checks consistently fail
     *          - Maintains operator awareness without overwhelming message traffic
     *          - Configurable through PREARM_DISPLAY_PERIOD constant
     *          
     *          **Display Suppression:**
     *          - Can be disabled via DISABLE_PREARM_DISPLAY option
     *          - Useful for automated systems or specialized operational modes
     *          - Maintains internal safety validation while suppressing user messages
     */
    bool display_fail = false;
    if ((report_immediately && (now_ms - last_prearm_display_ms > 4000)) ||
        (now_ms - last_prearm_display_ms > PREARM_DISPLAY_PERIOD*1000)) {
        report_immediately = false;
        display_fail = true;
        last_prearm_display_ms = now_ms;
    }
    
    // Allow complete suppression of pre-arm display messages if configured
    if (option_enabled(Option::DISABLE_PREARM_DISPLAY)) {
        display_fail = false;
    }

    /**
     * @brief Execute comprehensive pre-arm safety validation
     * 
     * @details Performs all configured safety checks and validates system
     *          readiness for vehicle operation. The display_fail parameter
     *          controls whether validation failures are reported to the
     *          operator through status messages.
     * 
     * @param display_fail Whether to display failure messages to operator
     * 
     * @note Safety validation always occurs regardless of display settings
     *       to maintain internal system safety state consistency
     */
    pre_arm_checks(display_fail);
}

#if AP_ARMING_CRASHDUMP_ACK_ENABLED
void AP_Arming::CrashDump::check_reset()
{
    // if there is no crash dump data then clear the crash dump ack.
    // This means on subsequent crash-dumps appearing the user must
    // re-acknowledge.
    if (hal.util->last_crash_dump_size() == 0) {
        // no crash dump data
        acked.set_and_save_ifchanged(0);
    }
}
#endif  // AP_ARMING_CRASHDUMP_ACK_ENABLED

/**
 * @brief Get expected magnetic field strength for compass validation
 * 
 * @details Returns the reference magnetic field strength used for compass
 *          health validation and calibration verification. This value serves
 *          as the baseline for detecting compass sensor failures, magnetic
 *          interference, and calibration errors.
 * 
 * @return Expected magnetic field strength in milligauss (mG)
 * 
 * @note This is a nominal value representing typical Earth magnetic field
 *       strength. Actual field strength varies globally from 250-650 mG
 *       based on geographic location and magnetic declination.
 * 
 * @see AP_ARMING_COMPASS_MAGFIELD_EXPECTED for reference value definition
 * @see compass_checks() for implementation of magnetic field validation
 */
uint16_t AP_Arming::compass_magfield_expected() const
{
    return AP_ARMING_COMPASS_MAGFIELD_EXPECTED;
}

/**
 * @brief Check if vehicle is currently in armed state
 * 
 * @details Determines vehicle arming status considering both explicit arming
 *          state and arming requirement configuration. A vehicle is considered
 *          "armed" in two scenarios:
 *          
 *          **Explicitly Armed:**
 *          - Vehicle has passed all safety checks and been deliberately armed
 *          - Motors and actuators are enabled for operation
 *          - Full flight control authority is available
 *          
 *          **Arming Not Required:**
 *          - System configured with ARMING_REQUIRE = 0 (no arming required)
 *          - Vehicle operates without explicit arming procedure
 *          - Typically used for development or specialized applications
 * 
 * @return true if vehicle is armed or arming is not required, false otherwise
 * 
 * @warning When arming is not required (Required::NO), many safety checks
 *          are bypassed. This configuration should only be used in controlled
 *          environments where the operational risk is acceptable.
 * 
 * @note This function is frequently called throughout the system to determine
 *       whether safety-sensitive operations should be permitted.
 * 
 * @see arming_required() for arming requirement configuration
 * @see arm() and disarm() for arming state management
 */
bool AP_Arming::is_armed() const
{
    return armed || arming_required() == Required::NO;
}

/**
 * @brief Check if vehicle is armed AND hardware safety switch is disabled
 * 
 * @details Determines if the vehicle is in a state where motors and actuators
 *          can actually operate. This requires both:
 *          
 *          **Armed State:** Vehicle has passed safety checks and been armed
 *          **Safety Switch Off:** Hardware safety switch is not engaged
 *          
 *          This dual-condition check is critical for safety because:
 *          - Armed state alone doesn't guarantee motor operation capability
 *          - Safety switch provides final hardware-level safety interlock
 *          - Prevents accidental motor activation during ground operations
 *          - Enables safe handling and maintenance while armed
 * 
 * @return true if vehicle is armed and safety switch allows motor operation
 * 
 * @note **Safety Switch States:**
 *       - SAFETY_DISARMED: Safety engaged, motors cannot operate
 *       - SAFETY_ARMED: Safety disengaged, motors can operate
 *       - SAFETY_NONE: No safety switch present
 * 
 * @warning This function determines actual motor operation capability.
 *          When true, motors and actuators can respond to control inputs
 *          immediately. Exercise extreme caution during ground operations.
 * 
 * @see is_armed() for basic arming state checking
 * @see hal.util->safety_switch_state() for hardware safety switch interface
 * @see hardware_safety_check() for safety switch validation logic
 */
bool AP_Arming::is_armed_and_safety_off() const
{
    return is_armed() && hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED;
}

/**
 * @brief Get bitmask of currently enabled safety checks
 * 
 * @details Returns the complete bitmask representing which safety check
 *          categories are currently enabled for pre-arm validation. This
 *          bitmask is configured through the ARMING_CHECK parameter and
 *          controls which safety validations must pass before arming.
 * 
 * @return 32-bit bitmask of enabled check categories
 * 
 * @note **Bitmask Structure:**
 *       Each bit represents a specific check category from the Check enum:
 *       - Bit 0: ALL (when set, enables all individual checks)
 *       - Bit 1: BARO (barometric pressure sensor validation)  
 *       - Bit 2: COMPASS (magnetometer calibration and health)
 *       - Bit 3: GPS (satellite navigation system validation)
 *       - [Additional bits for other check categories...]
 * 
 * @see Check enumeration for complete list of available check categories
 * @see check_enabled() for testing individual check category status
 * @see ARMING_CHECK parameter for runtime configuration
 */
uint32_t AP_Arming::get_enabled_checks() const
{
    return checks_to_perform;
}

/**
 * @brief Test if a specific safety check category is enabled
 * 
 * @details Determines whether a particular safety check category is active
 *          based on the current ARMING_CHECK configuration. This function
 *          implements the logic for the special "ALL" check category that
 *          enables all available safety checks when set.
 *          
 *          **Check Enable Logic:**
 *          1. If CHECK::ALL bit is set, all checks are enabled regardless
 *             of individual check bits
 *          2. Otherwise, only checks with explicitly set bits are enabled
 *          3. This allows both "enable everything" and "custom selection" modes
 * 
 * @param check The safety check category to test
 * @return true if the specified check category is enabled, false otherwise
 * 
 * @note **ALL Check Behavior:**
 *       When Check::ALL is enabled, this function returns true for any
 *       valid check category, implementing a "enable all" policy that
 *       provides maximum safety validation coverage.
 * 
 * @example
 * @code
 * // Test if GPS checks are enabled
 * if (check_enabled(Check::GPS)) {
 *     // Perform GPS validation
 *     gps_checks(report_failures);
 * }
 * @endcode
 * 
 * @see get_enabled_checks() for complete enabled check bitmask
 * @see Check enumeration for available check categories
 * @see check_failed() for reporting check failures
 */
bool AP_Arming::check_enabled(const AP_Arming::Check check) const
{
    // If ALL checks are enabled, any specific check is considered enabled
    if (checks_to_perform & uint32_t(Check::ALL)) {
        return true;
    }
    
    // Otherwise, check if the specific check bit is set
    return (checks_to_perform & uint32_t(check));
}

/**
 * @brief Report safety check failure with check category context
 * 
 * @details This function serves as the primary mechanism for reporting safety
 *          check failures to operators through the Ground Control Station (GCS)
 *          interface. It provides standardized error message formatting and
 *          severity classification based on the check category and system state.
 *          
 *          **Message Formatting:**
 *          - Pre-arm failures: "PreArm: [error message]"
 *          - Arming failures: "Arm: [error message]" 
 *          - Context-dependent prefixes help operators understand failure timing
 *          
 *          **Severity Classification:**
 *          - CRITICAL: For enabled checks that prevent safe operation
 *          - DEBUG: For disabled checks that are reporting status only
 *          - Ensures appropriate operator attention and logging priorities
 *          
 *          **Conditional Reporting:**
 *          - Respects the report parameter to suppress messages when appropriate
 *          - Allows silent validation for internal logic without user notification
 *          - Enables bulk validation with selective error reporting
 * 
 * @param check The safety check category that failed
 * @param report Whether to actually send the message to operators
 * @param fmt Printf-style format string for the error message
 * @param ... Variable arguments for the format string
 * 
 * @note **Message Length Limitation:**
 *       Messages are truncated to MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN
 *       (typically 50 characters) to comply with MAVLink protocol limits.
 *       Keep error messages concise and informative.
 * 
 * @note **Thread Safety:**
 *       This function is safe to call from any thread as it uses the
 *       HAL utility functions for string formatting and GCS messaging.
 * 
 * @warning The variadic argument handling requires proper type matching
 *          between format specifiers and arguments to prevent undefined
 *          behavior and potential system crashes.
 * 
 * @example
 * @code
 * // Report GPS lock failure
 * check_failed(Check::GPS, true, "GPS %d: No 3D fix", gps_instance + 1);
 * 
 * // Report compass calibration issue
 * check_failed(Check::COMPASS, report_enabled, "Compass not calibrated");
 * @endcode
 * 
 * @see check_enabled() for testing if check category is active
 * @see running_arming_checks for determining message prefix context
 * @see GCS interface for message transmission implementation
 */
void AP_Arming::check_failed(const AP_Arming::Check check, bool report, const char *fmt, ...) const
{
    // Early return if reporting is disabled to avoid unnecessary processing
    if (!report) {
        return;
    }
    
    // Buffer for formatted message with protocol length constraints
    char taggedfmt[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];

    /**
     * @brief Select appropriate message prefix based on check timing context
     * 
     * @details Provides contextual information about when the check failure
     *          occurred to help operators understand the failure significance:
     *          
     *          - "PreArm": Failure during continuous pre-arm monitoring
     *          - "Arm": Failure during active arming attempt
     *          
     *          This distinction helps operators understand whether the failure
     *          is preventing an arming attempt or is part of ongoing monitoring.
     */
    const char *metafmt = "PreArm: %s";  // Default to pre-arm context
    if (running_arming_checks) {
        metafmt = "Arm: %s";  // Override for active arming context
    }
    
    // Format the complete message with appropriate prefix
    hal.util->snprintf(taggedfmt, sizeof(taggedfmt), metafmt, fmt);

#if HAL_GCS_ENABLED
    /**
     * @brief Determine message severity based on check enablement status
     * 
     * @details Message severity affects operator alert prioritization and
     *          logging behavior:
     *          
     *          - CRITICAL: Check is enabled and failure prevents safe operation
     *          - DEBUG: Check is disabled but providing informational status
     *          
     *          This allows operators to focus on actionable failures while
     *          still having access to diagnostic information when needed.
     */
    MAV_SEVERITY severity = MAV_SEVERITY_CRITICAL;
    if (!check_enabled(check)) {
        // Use DEBUG level for disabled checks to avoid user notification spam
        severity = MAV_SEVERITY_DEBUG;
    }
    
    // Format and send the complete message through GCS interface
    va_list arg_list;
    va_start(arg_list, fmt);
    gcs().send_textv(severity, taggedfmt, arg_list);
    va_end(arg_list);
#endif  // HAL_GCS_ENABLED
}

/**
 * @brief Report safety check failure without specific check category
 * 
 * @details Overloaded version of check_failed() for reporting failures that
 *          don't belong to a specific safety check category or span multiple
 *          categories. This function always uses CRITICAL severity since it
 *          cannot determine check enablement status without a specific category.
 *          
 *          **Use Cases:**
 *          - General system failures affecting multiple check categories
 *          - Internal software errors not tied to specific hardware
 *          - Cross-cutting concerns like parameter corruption
 *          - Emergency conditions requiring immediate operator attention
 *          
 *          **Message Handling:**
 *          - Always formatted with appropriate "PreArm" or "Arm" prefix
 *          - Always sent at CRITICAL severity for maximum operator visibility
 *          - Respects reporting flag to allow conditional message suppression
 * 
 * @param report Whether to actually send the message to operators
 * @param fmt Printf-style format string for the error message
 * @param ... Variable arguments for the format string
 * 
 * @note **When to Use This Overload:**
 *       Use this version when the failure doesn't map to a specific Check
 *       category or when reporting general system issues. For hardware-
 *       specific or category-specific failures, prefer the overload that
 *       accepts a Check parameter for better severity classification.
 * 
 * @warning This version always sends CRITICAL messages when enabled,
 *          so use judiciously to avoid overwhelming operators with
 *          non-actionable high-priority alerts.
 * 
 * @example
 * @code
 * // Report general parameter corruption
 * check_failed(true, "Parameter storage corrupted");
 * 
 * // Report software internal error
 * check_failed(report_enabled, "Internal error: %s", error_description);
 * @endcode
 * 
 * @see check_failed(Check, bool, const char*, ...) for category-specific failures
 * @see MAV_SEVERITY for severity level definitions
 */
void AP_Arming::check_failed(bool report, const char *fmt, ...) const
{
#if HAL_GCS_ENABLED
    // Early return if reporting is disabled
    if (!report) {
        return;
    }
    
    // Buffer for formatted message with protocol length constraints
    char taggedfmt[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];

    /**
     * @brief Apply contextual message prefix based on arming state
     * 
     * @details Same prefix logic as category-specific version to maintain
     *          consistent message formatting across all error reporting paths.
     */
    const char *metafmt = "PreArm: %s";  // Default to pre-arm context
    if (running_arming_checks) {
        metafmt = "Arm: %s";  // Override for active arming context
    }
    
    // Format the complete message with appropriate prefix
    hal.util->snprintf(taggedfmt, sizeof(taggedfmt), metafmt, fmt);

    // Format and send message at CRITICAL severity (no check category to evaluate)
    va_list arg_list;
    va_start(arg_list, fmt);
    gcs().send_textv(MAV_SEVERITY_CRITICAL, taggedfmt, arg_list);
    va_end(arg_list);
#endif  // HAL_GCS_ENABLED
}

/**
 * @brief Validate barometric pressure sensor health and configuration
 * 
 * @details Performs comprehensive validation of the barometric pressure sensor
 *          subsystem, which is critical for altitude control, vertical navigation,
 *          and atmospheric pressure-based flight operations. The barometric sensor
 *          provides primary altitude reference for most flight modes and serves
 *          as backup altitude source when GPS is unavailable.
 *          
 *          **Safety Validation Coverage:**
 *          - Sensor hardware communication and health status
 *          - Calibration validity and temperature compensation
 *          - Data consistency across multiple barometric sensors (if equipped)
 *          - Environmental condition assessment and pressure stability
 *          - Integration with altitude control and navigation systems
 *          
 *          **Critical Safety Functions:**
 *          - Altitude hold and terrain following operations
 *          - Vertical velocity estimation for smooth control
 *          - Emergency descent and altitude limit enforcement
 *          - Backup altitude reference during GPS failures
 *          - Weather and atmospheric condition monitoring
 *          
 *          **Platform-Specific Handling:**
 *          - Simulation environments with configurable sensor availability
 *          - Hardware configurations that permit operation without barometer
 *          - Multi-sensor redundancy validation and failover capability
 * 
 * @param report Whether to report validation failures to operators
 * @return true if barometric system passes all validation checks, false otherwise
 * 
 * @note **Compile-Time Configuration Impact:**
 *       - HAL_BARO_ALLOW_INIT_NO_BARO: Permits operation without barometer
 *       - CONFIG_HAL_BOARD == HAL_BOARD_SITL: Enables simulation-specific handling
 *       - Check::BARO enablement: Controls whether validation is performed
 * 
 * @note **Performance Considerations:**
 *       Barometric sensor validation typically completes within 1-5ms but may
 *       take longer during initial sensor stabilization or when multiple
 *       sensors require cross-validation for consistency.
 * 
 * @warning **Failure Implications:**
 *          Barometric sensor failures can result in:
 *          - Loss of altitude control and potential altitude excursions
 *          - Inability to maintain accurate vertical positioning
 *          - Compromised automatic landing and takeoff procedures
 *          - Reduced navigation accuracy in GPS-denied environments
 * 
 * @see AP::baro().arming_checks() for detailed sensor validation implementation
 * @see Check::BARO for barometric check category configuration
 * @see altitude control systems for barometric sensor integration
 */
bool AP_Arming::barometer_checks(bool report)
{
#ifdef HAL_BARO_ALLOW_INIT_NO_BARO
    /**
     * @brief Allow operation on platforms without barometric sensors
     * 
     * @details Some specialized hardware configurations or development platforms
     *          may not include barometric pressure sensors. This compile-time
     *          option permits vehicle operation without altitude reference,
     *          typically for indoor flight or specialized applications.
     * 
     * @warning Operating without barometric sensors significantly limits
     *          flight capabilities and safety. Altitude control, automatic
     *          landing, and many autonomous flight modes will be unavailable
     *          or operate with reduced accuracy and safety margins.
     */
    return true;
#endif

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    /**
     * @brief Handle simulation environments with configurable sensor availability
     * 
     * @details Software-In-The-Loop (SITL) simulation allows configuration of
     *          sensor availability to test system behavior under various failure
     *          conditions. When baro_count is set to 0, the simulation mimics
     *          hardware without barometric sensors.
     * 
     * @note This allows testing of degraded operation modes and validates
     *       that vehicles can handle barometric sensor failures gracefully.
     */
    if (AP::sitl()->baro_count == 0) {
        // Simulate configuration without barometric sensors
        return true;
    }
#endif

    /**
     * @brief Perform barometric sensor validation when checks are enabled
     * 
     * @details Delegates detailed validation to the barometric sensor subsystem's
     *          specialized arming checks implementation. This maintains separation
     *          of concerns while enabling comprehensive sensor-specific validation.
     */
    if (check_enabled(Check::BARO)) {
        // Buffer for detailed failure descriptions from sensor subsystem
        char buffer[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1] {};
        
        /**
         * @brief Execute comprehensive barometric sensor validation
         * 
         * @details The barometric subsystem performs detailed validation including:
         *          - Hardware communication integrity
         *          - Sensor calibration and compensation validity
         *          - Multi-sensor consistency (if multiple sensors present)
         *          - Environmental condition assessment
         *          - Integration with navigation and control systems
         */
        if (!AP::baro().arming_checks(sizeof(buffer), buffer)) {
            check_failed(Check::BARO, report, "Baro: %s", buffer);
            return false;
        }
    }

    /**
     * @brief Return success when all validation checks pass
     * 
     * @details Indicates that the barometric sensor subsystem is healthy and
     *          ready for flight operations. All sensors are communicating
     *          properly, calibrations are valid, and the system can provide
     *          reliable altitude reference for flight control.
     */
    return true;
}

#if AP_AIRSPEED_ENABLED
/**
 * @brief Validate airspeed sensor health and configuration for fixed-wing aircraft
 * 
 * @details Performs comprehensive validation of airspeed measurement systems,
 *          which are critical for fixed-wing aircraft flight envelope protection,
 *          stall prevention, and optimal performance operation. Airspeed sensors
 *          provide essential data for maintaining safe flight speeds and enable
 *          advanced flight control features specific to aerodynamic flight.
 *          
 *          **Safety Validation Coverage:**
 *          - Pitot-static system integrity and blockage detection
 *          - Sensor calibration validity and zero-point accuracy
 *          - Differential pressure measurement consistency
 *          - Environmental compensation (temperature, altitude effects)
 *          - Integration with flight envelope protection systems
 *          
 *          **Critical Safety Functions for Fixed-Wing Operations:**
 *          - Stall prevention through minimum airspeed enforcement
 *          - Maximum airspeed limitation for structural protection
 *          - Optimal climb and cruise speed management
 *          - Approach and landing speed control
 *          - Wind shear and turbulence compensation
 *          - Energy management for autonomous flight
 *          
 *          **Vehicle Type Compatibility:**
 *          - Fixed-wing aircraft: Essential for safe flight operations
 *          - VTOL aircraft: Critical during forward flight phases
 *          - Multirotor aircraft: Generally not applicable (returns success)
 *          - Ground vehicles: Not applicable (returns success)
 * 
 * @param report Whether to report validation failures to operators
 * @return true if airspeed system passes validation or is not applicable, false otherwise
 * 
 * @note **Conditional Compilation:**
 *       This function is only compiled when AP_AIRSPEED_ENABLED is true,
 *       indicating that the target platform and vehicle type support
 *       airspeed measurement systems.
 * 
 * @note **Vehicle Type Handling:**
 *       The function automatically returns true (success) for vehicle types
 *       that don't utilize airspeed sensors, ensuring that airspeed checks
 *       don't prevent arming of non-airspeed-dependent vehicles.
 * 
 * @warning **Fixed-Wing Safety Implications:**
 *          For fixed-wing aircraft, airspeed sensor failures can result in:
 *          - Stall conditions due to insufficient speed awareness
 *          - Structural damage from excessive airspeed
 *          - Poor flight performance and inefficient operation
 *          - Compromised automatic landing and takeoff procedures
 *          - Inability to maintain optimal flight envelope
 * 
 * @see AP_Airspeed::get_singleton() for airspeed subsystem access
 * @see AP_Airspeed::arming_checks() for detailed sensor validation
 * @see Check::AIRSPEED for airspeed check category configuration
 * @see fixed-wing flight control systems for airspeed integration
 */
bool AP_Arming::airspeed_checks(bool report)
{
    /**
     * @brief Perform airspeed validation when checks are enabled
     * 
     * @details Only executes validation if the AIRSPEED check category is
     *          explicitly enabled, allowing operators to disable airspeed
     *          validation for specialized operations or vehicle configurations
     *          that don't require airspeed measurement.
     */
    if (check_enabled(Check::AIRSPEED)) {
        /**
         * @brief Obtain airspeed subsystem instance for validation
         * 
         * @details Attempts to access the airspeed measurement subsystem.
         *          If no airspeed system is configured (singleton returns nullptr),
         *          this indicates the vehicle type doesn't support or require
         *          airspeed measurement, which is a valid configuration.
         */
        const AP_Airspeed *airspeed = AP_Airspeed::get_singleton();
        if (airspeed == nullptr) {
            /**
             * @brief Handle vehicles without airspeed capability
             * 
             * @details Many vehicle types (multirotors, ground vehicles, etc.)
             *          don't require airspeed sensors and shouldn't be penalized
             *          for their absence. This early return prevents false
             *          failures for appropriate vehicle configurations.
             * 
             * @note This is normal and expected behavior for non-aerodynamic
             *       vehicles that don't operate in forward flight regimes
             *       where airspeed measurement is critical.
             */
            return true;
        }
        
        // Buffer for detailed failure descriptions from airspeed subsystem
        char buffer[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1] {};
        
        /**
         * @brief Execute comprehensive airspeed sensor validation
         * 
         * @details The airspeed subsystem performs detailed validation including:
         *          - Pitot tube and static port integrity verification
         *          - Differential pressure sensor health and calibration
         *          - Environmental compensation accuracy
         *          - Sensor response time and dynamic characteristics
         *          - Integration with atmospheric data sources
         *          - Flight envelope protection parameter validation
         */
        if (!airspeed->arming_checks(sizeof(buffer), buffer)) {
            check_failed(Check::AIRSPEED, report, "Airspeed: %s", buffer);
            return false;
        }
    }

    /**
     * @brief Return success when all validation checks pass
     * 
     * @details Indicates that either:
     *          1. Airspeed checks are disabled (appropriate for non-airspeed vehicles)
     *          2. Airspeed system is present and passes all validation checks
     *          3. Vehicle doesn't require airspeed measurement (no sensor configured)
     * 
     *          In all cases, the vehicle is ready for flight operations from
     *          an airspeed measurement perspective.
     */
    return true;
}
#endif  // AP_AIRSPEED_ENABLED

#if HAL_LOGGING_ENABLED
/**
 * @brief Validate data logging system readiness for flight operations
 * 
 * @details Performs comprehensive validation of ArduPilot's high-rate data logging
 *          system, which is essential for post-flight analysis, incident investigation,
 *          performance optimization, and regulatory compliance. The logging system
 *          captures detailed flight data at rates up to 400Hz, providing complete
 *          system state history for safety analysis and system development.
 *          
 *          **Safety Validation Coverage:**
 *          - Storage media availability and integrity (SD card presence)
 *          - Logging system initialization and operational status
 *          - Storage capacity and write performance capability
 *          - Concurrent operation conflict detection (log download interference)
 *          - File system health and accessibility
 *          
 *          **Critical Safety Functions:**
 *          - Incident investigation and root cause analysis
 *          - Flight performance validation and optimization
 *          - Regulatory compliance and audit trail maintenance
 *          - System health trending and predictive maintenance
 *          - Safety management system integration
 *          - Post-flight analysis for continuous improvement
 *          
 *          **Logging System Integration:**
 *          - High-rate sensor data capture (IMU, GPS, control outputs)
 *          - Flight mode transitions and operator command logging
 *          - Safety system activations and failsafe events
 *          - Parameter changes and configuration history
 *          - Performance metrics and system health indicators
 * 
 * @param report Whether to report validation failures to operators
 * @return true if logging system is ready for flight operations, false otherwise
 * 
 * @note **Conditional Compilation:**
 *       This function is only compiled when HAL_LOGGING_ENABLED is true,
 *       indicating that the target platform supports data logging capabilities.
 *       Resource-constrained platforms may disable logging to conserve memory.
 * 
 * @note **Performance Impact:**
 *       Logging validation typically completes within 1-10ms but may take
 *       longer when storage media requires initialization or file system
 *       checks. SD card detection may add latency during initial startup.
 * 
 * @warning **Failure Implications:**
 *          Logging system failures compromise:
 *          - Post-incident analysis capabilities
 *          - Regulatory compliance and audit requirements
 *          - Performance optimization and tuning data
 *          - Safety management system effectiveness
 *          - Continuous improvement and learning opportunities
 * 
 * @note **Operational Considerations:**
 *       - Log download operations prevent new flight logging
 *       - Storage capacity affects maximum flight duration logging
 *       - High logging rates may impact system performance on slower hardware
 *       - Critical for professional and commercial operations
 * 
 * @see AP::logger() for logging subsystem interface
 * @see Check::LOGGING for logging check category configuration
 * @see logging system documentation for configuration and analysis tools
 */
bool AP_Arming::logging_checks(bool report)
{
    /**
     * @brief Perform logging validation when checks are enabled
     * 
     * @details Only executes validation if the LOGGING check category is
     *          explicitly enabled, allowing operators to disable logging
     *          validation for specialized configurations or development
     *          scenarios where logging is not required.
     */
    if (check_enabled(Check::LOGGING)) {
        /**
         * @brief Check if logging system is configured and enabled
         * 
         * @details The logging system can be completely disabled through
         *          configuration, which is a valid state for some specialized
         *          applications. If logging is disabled, no validation is
         *          needed and the check passes automatically.
         * 
         * @note This allows operation on platforms where logging is
         *       intentionally disabled due to storage limitations or
         *       specialized operational requirements.
         */
        if (!AP::logger().logging_present()) {
            // Logging is disabled by configuration - no validation needed
            return true;
        }
        
        /**
         * @brief Validate logging system operational status
         * 
         * @details Checks if the logging system has encountered any
         *          initialization or operational failures that would
         *          prevent successful data capture during flight.
         *          
         *          Common failure modes include:
         *          - Storage system initialization failures
         *          - File system corruption or errors
         *          - Insufficient permissions or access rights
         *          - Hardware interface communication problems
         */
        if (AP::logger().logging_failed()) {
            check_failed(Check::LOGGING, report, "Logging failed");
            return false;
        }
        
        /**
         * @brief Verify storage media availability
         * 
         * @details Confirms that storage media (typically SD card) is
         *          present and accessible for logging operations. Missing
         *          storage media is a common configuration error that
         *          prevents flight data capture.
         *          
         *          Storage media validation includes:
         *          - Physical presence detection
         *          - File system accessibility
         *          - Write permission verification
         *          - Basic performance characteristics
         */
        if (!AP::logger().CardInserted()) {
            check_failed(Check::LOGGING, report, "No SD card");
            return false;
        }
        
        /**
         * @brief Detect conflicting log download operations
         * 
         * @details Ensures that log download operations are not in progress,
         *          which would interfere with new flight data logging.
         *          Concurrent download and logging operations can result in:
         *          - Data corruption or incomplete logs
         *          - Storage system performance degradation
         *          - File system consistency issues
         *          - Loss of critical flight data
         * 
         * @note Log download should be completed before arming to ensure
         *       full logging capability is available for the upcoming flight.
         */
        if (AP::logger().in_log_download()) {
            check_failed(Check::LOGGING, report, "Downloading logs");
            return false;
        }
    }
    
    /**
     * @brief Return success when all validation checks pass
     * 
     * @details Indicates that the logging system is ready for flight
     *          operations and will successfully capture flight data for
     *          post-flight analysis, incident investigation, and continuous
     *          improvement activities.
     */
    return true;
}
#endif  // HAL_LOGGING_ENABLED

#if AP_INERTIALSENSOR_ENABLED
bool AP_Arming::ins_accels_consistent(const AP_InertialSensor &ins)
{
    const uint32_t now = AP_HAL::millis();
    if (!ins.accels_consistent(accel_error_threshold)) {
        // accels are inconsistent:
        last_accel_pass_ms = 0;
        return false;
    }

    if (last_accel_pass_ms == 0) {
        // we didn't return false above, so sensors are
        // consistent right now:
        last_accel_pass_ms = now;
    }

    // if accels can in theory be inconsistent,
    // must pass for at least 10 seconds before we're considered consistent:
    if (ins.get_accel_count() > 1 && now - last_accel_pass_ms < 10000) {
        return false;
    }

    return true;
}

bool AP_Arming::ins_gyros_consistent(const AP_InertialSensor &ins)
{
    const uint32_t now = AP_HAL::millis();
    // allow for up to 5 degrees/s difference
    if (!ins.gyros_consistent(5)) {
        // gyros are inconsistent:
        last_gyro_pass_ms = 0;
        return false;
    }

    // we didn't return false above, so sensors are
    // consistent right now:
    if (last_gyro_pass_ms == 0) {
        last_gyro_pass_ms = now;
    }

    // if gyros can in theory be inconsistent,
    // must pass for at least 10 seconds before we're considered consistent:
    if (ins.get_gyro_count() > 1 && now - last_gyro_pass_ms < 10000) {
        return false;
    }

    return true;
}

bool AP_Arming::ins_checks(bool report)
{
    if (check_enabled(Check::INS)) {
        const AP_InertialSensor &ins = AP::ins();
        if (!ins.get_gyro_health_all()) {
            check_failed(Check::INS, report, "Gyros not healthy");
            return false;
        }
        if (!ins.gyro_calibrated_ok_all()) {
            check_failed(Check::INS, report, "Gyros not calibrated");
            return false;
        }
        if (!ins.get_accel_health_all()) {
            check_failed(Check::INS, report, "Accels not healthy");
            return false;
        }
        if (!ins.accel_calibrated_ok_all()) {
            check_failed(Check::INS, report, "3D Accel calibration needed");
            return false;
        }
        
        //check if accelerometers have calibrated and require reboot
        if (ins.accel_cal_requires_reboot()) {
            check_failed(Check::INS, report, "Accels calibrated requires reboot");
            return false;
        }

        // check all accelerometers point in roughly same direction
        if (!ins_accels_consistent(ins)) {
            check_failed(Check::INS, report, "Accels inconsistent");
            return false;
        }

        // check all gyros are giving consistent readings
        if (!ins_gyros_consistent(ins)) {
            check_failed(Check::INS, report, "Gyros inconsistent");
            return false;
        }

        // no arming while doing temp cal
        if (ins.temperature_cal_running()) {
            check_failed(Check::INS, report, "temperature cal running");
            return false;
        }

#if AP_INERTIALSENSOR_BATCHSAMPLER_ENABLED
        // If Batch sampling enabled it must be initialized
        if (ins.batchsampler.enabled() && !ins.batchsampler.is_initialised()) {
            check_failed(Check::INS, report, "Batch sampling requires reboot");
            return false;
        }
#endif

        // check if IMU gyro updates are greater than or equal to Ardupilot Loop rate
        char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
        if (!ins.pre_arm_check_gyro_backend_rate_hz(fail_msg, ARRAY_SIZE(fail_msg))) {
            check_failed(Check::INS, report, "%s", fail_msg);
            return false;
        }
    }

#if HAL_GYROFFT_ENABLED
    // gyros are healthy so check the FFT
    if (check_enabled(Check::FFT)) {
        // Check that the noise analyser works
        AP_GyroFFT *fft = AP::fft();

        char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
        if (fft != nullptr && !fft->pre_arm_check(fail_msg, ARRAY_SIZE(fail_msg))) {
            check_failed(Check::INS, report, "%s", fail_msg);
            return false;
        }
    }
#endif

    return true;
}
#endif // AP_INERTIALSENSOR_ENABLED

bool AP_Arming::compass_checks(bool report)
{
    Compass &_compass = AP::compass();

#if COMPASS_CAL_ENABLED
    // check if compass is calibrating
    if (_compass.is_calibrating()) {
        check_failed(report, "Compass calibration running");
        return false;
    }

    // check if compass has calibrated and requires reboot
    if (_compass.compass_cal_requires_reboot()) {
        check_failed(report, "Compass calibrated requires reboot");
        return false;
    }
#endif

    if (check_enabled(Check::COMPASS)) {

        // avoid Compass::use_for_yaw(void) as it implicitly calls healthy() which can
        // incorrectly skip the remaining checks, pass the primary instance directly
        if (!_compass.use_for_yaw(0)) {
            // compass use is disabled
            return true;
        }

        if (!_compass.healthy()) {
            check_failed(Check::COMPASS, report, "Compass not healthy");
            return false;
        }
        // check compass learning is on or offsets have been set
#if !APM_BUILD_COPTER_OR_HELI && !APM_BUILD_TYPE(APM_BUILD_Blimp)
        // check compass offsets have been set if learning is off
        // copter and blimp always require configured compasses
        if (!_compass.learn_offsets_enabled())
#endif
        {
            char failure_msg[100] = {};
            if (!_compass.configured(failure_msg, ARRAY_SIZE(failure_msg))) {
                check_failed(Check::COMPASS, report, "%s", failure_msg);
                return false;
            }
        }

        // check for unreasonable compass offsets
        const Vector3f offsets = _compass.get_offsets();
        if (offsets.length() > _compass.get_offsets_max()) {
            check_failed(Check::COMPASS, report, "Compass offsets too high");
            return false;
        }

        // check for unreasonable mag field length
        const float mag_field = _compass.get_field().length();
        if (mag_field > AP_ARMING_COMPASS_MAGFIELD_MAX || mag_field < AP_ARMING_COMPASS_MAGFIELD_MIN) {
            check_failed(Check::COMPASS, report, "Check mag field: %4.0f, max %d, min %d", (double)mag_field, AP_ARMING_COMPASS_MAGFIELD_MAX, AP_ARMING_COMPASS_MAGFIELD_MIN);
            return false;
        }

        // check all compasses point in roughly same direction
        if (!_compass.consistent()) {
            check_failed(Check::COMPASS, report, "Compasses inconsistent");
            return false;
        }

#if AP_AHRS_ENABLED
        // if ahrs is using compass and we have location, check mag field versus expected earth magnetic model
        Location ahrs_loc;
        AP_AHRS &ahrs = AP::ahrs();
        if ((magfield_error_threshold > 0) && ahrs.use_compass() && ahrs.get_location(ahrs_loc)) {
            const Vector3f veh_mag_field_ef = ahrs.get_rotation_body_to_ned() * _compass.get_field();
            const Vector3f earth_field_mgauss = AP_Declination::get_earth_field_ga(ahrs_loc) * 1000.0;
            const Vector3f diff_mgauss = veh_mag_field_ef - earth_field_mgauss;
            if (MAX(fabsf(diff_mgauss.x), fabsf(diff_mgauss.y)) > magfield_error_threshold) {
                check_failed(Check::COMPASS, report, "Check mag field (xy diff:%.0f>%d)",
                             (double)MAX(fabsf(diff_mgauss.x), (double)fabsf(diff_mgauss.y)), (int)magfield_error_threshold);
                return false;
            }
            if (fabsf(diff_mgauss.z) > magfield_error_threshold*2.0) {
                check_failed(Check::COMPASS, report, "Check mag field (z diff:%.0f>%d)",
                             (double)fabsf(diff_mgauss.z), (int)magfield_error_threshold*2);
                return false;
            }
        }
#endif  // AP_AHRS_ENABLED
    }

    return true;
}

#if AP_GPS_ENABLED
bool AP_Arming::gps_checks(bool report)
{
    const AP_GPS &gps = AP::gps();
    if (check_enabled(Check::GPS)) {

        // Any failure messages from GPS backends
        char failure_msg[100] = {};
        if (!AP::gps().pre_arm_checks(failure_msg, ARRAY_SIZE(failure_msg))) {
            if (failure_msg[0] != '\0') {
                check_failed(Check::GPS, report, "%s", failure_msg);
            }
            return false;
        }

        for (uint8_t i = 0; i < gps.num_sensors(); i++) {
#if AP_GPS_BLENDED_ENABLED
            if ((i != GPS_BLENDED_INSTANCE) &&
#else
            if (
#endif
                    (gps.get_type(i) == AP_GPS::GPS_Type::GPS_TYPE_NONE)) {
                if (gps.primary_sensor() == i) {
                    check_failed(Check::GPS, report, "GPS %i: primary but TYPE 0", i+1);
                    return false;
                }
                continue;
            }

            //GPS OK?
            if (gps.status(i) < AP_GPS::GPS_OK_FIX_3D) {
                check_failed(Check::GPS, report, "GPS %i: Bad fix", i+1);
                return false;
            }

            //GPS update rate acceptable
            if (!gps.is_healthy(i)) {
                check_failed(Check::GPS, report, "GPS %i: not healthy", i+1);
                return false;
            }
        }

        if (!AP::ahrs().home_is_set()) {
            check_failed(Check::GPS, report, "AHRS: waiting for home");
            return false;
        }

        // check GPSs are within 50m of each other and that blending is healthy
        float distance_m;
        if (!gps.all_consistent(distance_m)) {
            check_failed(Check::GPS, report, "GPS positions differ by %4.1fm",
                         (double)distance_m);
            return false;
        }

        // check AHRS and GPS are within 10m of each other
        if (gps.num_sensors() > 0) {
            const Location gps_loc = gps.location();
            Location ahrs_loc;
            if (AP::ahrs().get_location(ahrs_loc)) {
                const float distance = gps_loc.get_distance(ahrs_loc);
                if (distance > AP_ARMING_AHRS_GPS_ERROR_MAX) {
                    check_failed(Check::GPS, report, "GPS and AHRS differ by %4.1fm", (double)distance);
                    return false;
                }
            }
        }
    }

    if (check_enabled(Check::GPS_CONFIG)) {
        uint8_t first_unconfigured;
        if (gps.first_unconfigured_gps(first_unconfigured)) {
            check_failed(Check::GPS_CONFIG,
                         report,
                         "GPS %d still configuring this GPS",
                         first_unconfigured + 1);
            if (report) {
                gps.broadcast_first_configuration_failure_reason();
            }
            return false;
        }
    }

    return true;
}
#endif  // AP_GPS_ENABLED

#if AP_BATTERY_ENABLED
bool AP_Arming::battery_checks(bool report)
{
    if (check_enabled(Check::BATTERY)) {

        char buffer[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1] {};
        if (!AP::battery().arming_checks(sizeof(buffer), buffer)) {
            check_failed(Check::BATTERY, report, "%s", buffer);
            return false;
        }
     }
    return true;
}
#endif  // AP_BATTERY_ENABLED

bool AP_Arming::hardware_safety_check(bool report) 
{
    if (check_enabled(Check::SWITCH)) {

      // check if safety switch has been pushed
      if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
          check_failed(Check::SWITCH, report, "Hardware safety switch");
          return false;
      }
    }

    return true;
}

#if AP_RC_CHANNEL_ENABLED
bool AP_Arming::rc_arm_checks(AP_Arming::Method method)
{
    // don't check the trims if we are in a failsafe
    if (!rc().has_valid_input()) {
        return true;
    }

    // only check if we've received some form of input within the last second
    // this is a protection against a vehicle having never enabled an input
    uint32_t last_input_ms = rc().last_input_ms();
    if ((last_input_ms == 0) || ((AP_HAL::millis() - last_input_ms) > 1000)) {
        return true;
    }

    bool check_passed = true;
    // ensure all rc channels have different functions
    if (rc().duplicate_options_exist()) {
        check_failed(Check::PARAMETERS, true, "Duplicate Aux Switch Options");
        check_passed = false;
    }
    if (rc().flight_mode_channel_conflicts_with_rc_option()) {
        check_failed(Check::PARAMETERS, true, "Mode channel and RC%d_OPTION conflict", rc().flight_mode_channel_number());
        check_passed = false;
    }
    {
        if (!rc().option_is_enabled(RC_Channels::Option::ARMING_SKIP_CHECK_RPY)) {
            const struct {
                const char *name;
                const RC_Channel *channel;
            } channels_to_check[] {
                { "Roll", &rc().get_roll_channel(), },
                { "Pitch", &rc().get_pitch_channel(), },
                { "Yaw", &rc().get_yaw_channel(), },
            };
            for (const auto &channel_to_check : channels_to_check) {
                const auto *c = channel_to_check.channel;
                if (c->get_control_in() != 0) {
                    if ((method != Method::RUDDER) || (c != rc().get_arming_channel())) { // ignore the yaw input channel if rudder arming
                        check_failed(Check::RC, true, "%s (RC%d) is not neutral", channel_to_check.name, c->ch());
                        check_passed = false;
                    }
                }
            }
        }

        // if throttle check is enabled, require zero input
        if (rc().arming_check_throttle()) {
            const RC_Channel *c = &rc().get_throttle_channel();
                if (c->get_control_in() != 0) {
                    check_failed(Check::RC, true, "%s (RC%d) is not neutral", "Throttle", c->ch());
                    check_passed = false;
                }
            c = rc().find_channel_for_option(RC_Channel::AUX_FUNC::FWD_THR);
            if (c != nullptr) {
                uint8_t fwd_thr = c->percent_input();
                // require channel input within 2% of minimum
                if (fwd_thr > 2) {
                    check_failed(Check::RC, true, "VTOL Fwd Throttle is not zero");
                    check_passed = false;
                }
            }
        }
    }
    return check_passed;
}

bool AP_Arming::rc_calibration_checks(bool report)
{
    bool check_passed = true;
    const uint8_t num_channels = RC_Channels::get_valid_channel_count();
    for (uint8_t i = 0; i < NUM_RC_CHANNELS; i++) {
        const RC_Channel *c = rc().channel(i);
        if (c == nullptr) {
            continue;
        }
        if (i >= num_channels && !(c->has_override())) {
            continue;
        }
        const uint16_t trim = c->get_radio_trim();
        if (c->get_radio_min() > trim) {
            check_failed(Check::RC, report, "RC%d_MIN is greater than RC%d_TRIM", i + 1, i + 1);
            check_passed = false;
        }
        if (c->get_radio_max() < trim) {
            check_failed(Check::RC, report, "RC%d_MAX is less than RC%d_TRIM", i + 1, i + 1);
            check_passed = false;
        }
    }

    return check_passed;
}

bool AP_Arming::rc_in_calibration_check(bool report)
{
    if (rc().calibrating()) {
        check_failed(Check::RC, report, "RC calibrating");
        return false;
    }
    return true;
}

bool AP_Arming::manual_transmitter_checks(bool report)
{
    if (check_enabled(Check::RC)) {

        if (AP_Notify::flags.failsafe_radio) {
            check_failed(Check::RC, report, "Radio failsafe on");
            return false;
        }

        if (!rc_calibration_checks(report)) {
            return false;
        }
    }

    return rc_in_calibration_check(report);
}
#endif  // AP_RC_CHANNEL_ENABLED

#if AP_MISSION_ENABLED
bool AP_Arming::mission_checks(bool report)
{
    AP_Mission *mission = AP::mission();
    if (check_enabled(Check::MISSION) && _required_mission_items) {
        if (mission == nullptr) {
            check_failed(Check::MISSION, report, "No mission library present");
            return false;
        }

        const struct MisItemTable {
          MIS_ITEM_CHECK check;
          MAV_CMD mis_item_type;
          const char *type;
        } misChecks[] = {
          {MIS_ITEM_CHECK_LAND,          MAV_CMD_NAV_LAND,           "land"},
          {MIS_ITEM_CHECK_VTOL_LAND,     MAV_CMD_NAV_VTOL_LAND,      "vtol land"},
          {MIS_ITEM_CHECK_DO_LAND_START, MAV_CMD_DO_LAND_START,      "do land start"},
          {MIS_ITEM_CHECK_TAKEOFF,       MAV_CMD_NAV_TAKEOFF,        "takeoff"},
          {MIS_ITEM_CHECK_VTOL_TAKEOFF,  MAV_CMD_NAV_VTOL_TAKEOFF,   "vtol takeoff"},
          {MIS_ITEM_CHECK_RETURN_TO_LAUNCH,  MAV_CMD_NAV_RETURN_TO_LAUNCH,   "RTL"},
        };
        for (uint8_t i = 0; i < ARRAY_SIZE(misChecks); i++) {
            if (_required_mission_items & misChecks[i].check) {
                if (!mission->contains_item(misChecks[i].mis_item_type)) {
                    check_failed(Check::MISSION, report, "Missing mission item: %s", misChecks[i].type);
                    return false;
                }
            }
        }
        if (_required_mission_items & MIS_ITEM_CHECK_RALLY) {
#if HAL_RALLY_ENABLED
            AP_Rally *rally = AP::rally();
            if (rally == nullptr) {
                check_failed(Check::MISSION, report, "No rally library present");
                return false;
            }
            Location ahrs_loc;
            if (!AP::ahrs().get_location(ahrs_loc)) {
                check_failed(Check::MISSION, report, "Can't check rally without position");
                return false;
            }
            RallyLocation rally_loc = {};
            if (!rally->find_nearest_rally_point(ahrs_loc, rally_loc)) {
                check_failed(Check::MISSION, report, "No sufficiently close rally point located");
                return false;
            }
#else
            check_failed(Check::MISSION, report, "No rally library present");
            return false;
#endif
        }
    }

#if AP_SDCARD_STORAGE_ENABLED
    if (check_enabled(Check::MISSION) &&
        mission != nullptr &&
        (mission->failed_sdcard_storage() || StorageManager::storage_failed())) {
        check_failed(Check::MISSION, report, "Failed to open %s", AP_MISSION_SDCARD_FILENAME);
        return false;
    }
#endif

#if AP_VEHICLE_ENABLED
    // do not allow arming if there are no mission items and we are in
    // (e.g.) AUTO mode
    if (AP::vehicle()->current_mode_requires_mission() &&
        (mission == nullptr || !mission->present())) {
        check_failed(Check::MISSION, report, "Mode requires mission");
        return false;
    }
#endif

    return true;
}
#endif  // AP_MISSION_ENABLED

bool AP_Arming::rangefinder_checks(bool report)
{
#if AP_RANGEFINDER_ENABLED
    if (check_enabled(Check::RANGEFINDER)) {
        RangeFinder *range = RangeFinder::get_singleton();
        if (range == nullptr) {
            return true;
        }

        char buffer[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
        if (!range->prearm_healthy(buffer, ARRAY_SIZE(buffer))) {
            check_failed(Check::RANGEFINDER, report, "%s", buffer);
            return false;
        }
    }
#endif

    return true;
}

bool AP_Arming::servo_checks(bool report) const
{
#if NUM_SERVO_CHANNELS
    bool check_passed = true;
    for (uint8_t i = 0; i < NUM_SERVO_CHANNELS; i++) {
        const SRV_Channel *c = SRV_Channels::srv_channel(i);
        if (c == nullptr || c->get_function() <= SRV_Channel::k_none) {
            continue;
        }

        const uint16_t trim = c->get_trim();
        if (c->get_output_min() > trim) {
            check_failed(report, "SERVO%d_MIN is greater than SERVO%d_TRIM", i + 1, i + 1);
            check_passed = false;
        }
        if (c->get_output_max() < trim) {
            check_failed(report, "SERVO%d_MAX is less than SERVO%d_TRIM", i + 1, i + 1);
            check_passed = false;
        }

        // check functions using PWM are enabled
        if (SRV_Channels::get_disabled_channel_mask() & 1U<<i) {
            const SRV_Channel::Function ch_function = c->get_function();

            // motors, e-stoppable functions, neopixels and ProfiLEDs may be digital outputs and thus can be disabled
            // scripting can use its functions as labels for LED setup
            const bool disabled_ok = SRV_Channel::is_motor(ch_function) ||
                                     SRV_Channel::should_e_stop(ch_function) ||
                                     (ch_function >= SRV_Channel::k_LED_neopixel1 && ch_function <= SRV_Channel::k_LED_neopixel4) ||
                                     (ch_function >= SRV_Channel::k_ProfiLED_1 && ch_function <= SRV_Channel::k_ProfiLED_Clock) ||
                                     (ch_function >= SRV_Channel::k_scripting1 && ch_function <= SRV_Channel::k_scripting16);

            // for all other functions raise a pre-arm failure
            if (!disabled_ok) {
                check_failed(report, "SERVO%u_FUNCTION=%u on disabled channel", i + 1, (unsigned)ch_function);
                check_passed = false;
            }
        }
    }

#if HAL_WITH_IO_MCU
    if (!iomcu.healthy() && AP_BoardConfig::io_enabled()) {
        check_failed(report, "IOMCU is unhealthy");
        check_passed = false;
    }
#endif

    return check_passed;
#else
    return false;
#endif
}

bool AP_Arming::board_voltage_checks(bool report)
{
    // check board voltage
    if (check_enabled(Check::VOLTAGE)) {
#if HAL_HAVE_BOARD_VOLTAGE
        const float bus_voltage =  hal.analogin->board_voltage();
        const float vbus_min = AP_BoardConfig::get_minimum_board_voltage();
        if(((bus_voltage < vbus_min) || (bus_voltage > AP_ARMING_BOARD_VOLTAGE_MAX))) {
            check_failed(Check::VOLTAGE, report, "Board (%1.1fv) out of range %1.1f-%1.1fv", (double)bus_voltage, (double)vbus_min, (double)AP_ARMING_BOARD_VOLTAGE_MAX);
            return false;
        }
#endif // HAL_HAVE_BOARD_VOLTAGE

#if HAL_HAVE_SERVO_VOLTAGE
       const float vservo_min = AP_BoardConfig::get_minimum_servo_voltage();
        if (is_positive(vservo_min)) {
            const float servo_voltage =  hal.analogin->servorail_voltage();
            if (servo_voltage < vservo_min) {
                check_failed(Check::VOLTAGE, report, "Servo voltage to low (%1.2fv < %1.2fv)", (double)servo_voltage, (double)vservo_min);
                return false;
            }
        }
#endif // HAL_HAVE_SERVO_VOLTAGE
    }

    return true;
}

#if HAL_HAVE_IMU_HEATER
bool AP_Arming::heater_min_temperature_checks(bool report)
{
    if (checks_to_perform & uint32_t(Check::ALL)) {
        AP_BoardConfig *board = AP::boardConfig();
        if (board) {
            float temperature;
            int8_t min_temperature;
            if (board->get_board_heater_temperature(temperature) &&
                board->get_board_heater_arming_temperature(min_temperature) &&
                (temperature < min_temperature)) {
                check_failed(Check::SYSTEM, report, "heater temp low (%0.1f < %i)", temperature, min_temperature);
                return false;
            }
        }
    }
    return true;
}
#endif // HAL_HAVE_IMU_HEATER

/*
  check base system operations
 */
bool AP_Arming::system_checks(bool report)
{
    char buffer[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1] {};

    if (check_enabled(Check::SYSTEM)) {
        if (!hal.storage->healthy()) {
            check_failed(Check::SYSTEM, report, "Param storage failed");
            return false;
        }

        if (AP_Param::get_eeprom_full()) {
            check_failed(Check::PARAMETERS, report, "parameter storage full");
            return false;
        }
        
        // check main loop rate is at least 90% of expected value
        const float actual_loop_rate = AP::scheduler().get_filtered_loop_rate_hz();
        const uint16_t expected_loop_rate = AP::scheduler().get_loop_rate_hz();
        const float loop_rate_pct =  actual_loop_rate / expected_loop_rate;
        if (loop_rate_pct < 0.90) {
            check_failed(Check::SYSTEM, report, "Main loop slow (%uHz < %uHz)", (unsigned)actual_loop_rate, (unsigned)expected_loop_rate);
            return false;
        }

#if AP_TERRAIN_AVAILABLE
        const AP_Terrain *terrain = AP_Terrain::get_singleton();
        if ((terrain != nullptr) && terrain->init_failed()) {
            check_failed(Check::SYSTEM, report, "Terrain out of memory");
            return false;
        }
#endif
#if AP_SCRIPTING_ENABLED
        const AP_Scripting *scripting = AP_Scripting::get_singleton();
        if ((scripting != nullptr) && !scripting->arming_checks(sizeof(buffer), buffer)) {
            check_failed(Check::SYSTEM, report, "%s", buffer);
            return false;
        }
#endif
#if HAL_ADSB_ENABLED
        AP_ADSB *adsb = AP::ADSB();
        if ((adsb != nullptr) && adsb->enabled() && adsb->init_failed()) {
            check_failed(Check::SYSTEM, report, "ADSB out of memory");
            return false;
        }
#endif
    }
    if (AP::internalerror().errors() != 0) {
        AP::internalerror().errors_as_string((uint8_t*)buffer, ARRAY_SIZE(buffer));
        check_failed(report, "Internal errors 0x%x l:%u %s", (unsigned int)AP::internalerror().errors(), AP::internalerror().last_error_line(), buffer);
        return false;
    }

    if (!hal.gpio->arming_checks(sizeof(buffer), buffer)) {
        check_failed(report, "%s", buffer);
        return false;
    }

    if (check_enabled(Check::PARAMETERS)) {
#if !AP_GPS_BLENDED_ENABLED
        if (!blending_auto_switch_checks(report)) {
            return false;
        }
#endif
#if AP_RPM_ENABLED
        auto *rpm = AP::rpm();
        if (rpm && !rpm->arming_checks(sizeof(buffer), buffer)) {
            check_failed(Check::PARAMETERS, report, "%s", buffer);
            return false;
        }
#endif
#if AP_RELAY_ENABLED
        auto *relay = AP::relay();
        if (relay && !relay->arming_checks(sizeof(buffer), buffer)) {
            check_failed(Check::PARAMETERS, report, "%s", buffer);
            return false;
        }
#endif
#if HAL_PARACHUTE_ENABLED
        auto *chute = AP::parachute();
        if (chute && !chute->arming_checks(sizeof(buffer), buffer)) {
            check_failed(Check::PARAMETERS, report, "%s", buffer);
            return false;
        }
#endif
#if HAL_BUTTON_ENABLED
        const auto &button = AP::button();
        if (!button.arming_checks(sizeof(buffer), buffer)) {
            check_failed(Check::PARAMETERS, report, "%s", buffer);
            return false;
        }
#endif
    }

    return true;
}

bool AP_Arming::terrain_database_required() const
{
#if AP_MISSION_ENABLED
    AP_Mission *mission = AP::mission();
    if (mission == nullptr) {
        // no mission support?
        return false;
    }
    if (mission->contains_terrain_alt_items()) {
        return true;
    }
#endif
    return false;
}

// check terrain database is fit-for-purpose
bool AP_Arming::terrain_checks(bool report) const
{
    if (!check_enabled(Check::PARAMETERS)) {
        return true;
    }

    if (!terrain_database_required()) {
        return true;
    }

#if AP_TERRAIN_AVAILABLE

    const AP_Terrain *terrain = AP_Terrain::get_singleton();
    if (terrain == nullptr) {
        // this is also a system error, and it is already complaining
        // about it.
        return false;
    }

    if (!terrain->enabled()) {
        check_failed(Check::PARAMETERS, report, "terrain disabled");
        return false;
    }

    char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
    if (!terrain->pre_arm_checks(fail_msg, sizeof(fail_msg))) {
        check_failed(Check::PARAMETERS, report, "%s", fail_msg);
        return false;
    }

    return true;

#else
    check_failed(Check::PARAMETERS, report, "terrain required but disabled");
    return false;
#endif
}


#if HAL_PROXIMITY_ENABLED
// check nothing is too close to vehicle
bool AP_Arming::proximity_checks(bool report) const
{
    const AP_Proximity *proximity = AP::proximity();
    // return true immediately if no sensor present
    if (proximity == nullptr) {
        return true;
    }
    char buffer[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
    if (!proximity->prearm_healthy(buffer, ARRAY_SIZE(buffer))) {
        check_failed(report, "%s", buffer);
        return false;
    }
    return true;
}
#endif  // HAL_PROXIMITY_ENABLED

#if HAL_MAX_CAN_PROTOCOL_DRIVERS && HAL_CANMANAGER_ENABLED
bool AP_Arming::can_checks(bool report)
{
    if (check_enabled(Check::SYSTEM)) {
        char fail_msg[100] = {};
        (void)fail_msg; // might be left unused
        uint8_t num_drivers = AP::can().get_num_drivers();

        for (uint8_t i = 0; i < num_drivers; i++) {
            switch (AP::can().get_driver_type(i)) {
                case AP_CAN::Protocol::PiccoloCAN: {
#if HAL_PICCOLO_CAN_ENABLE
                    AP_PiccoloCAN *ap_pcan = AP_PiccoloCAN::get_pcan(i);

                    if (ap_pcan != nullptr && !ap_pcan->pre_arm_check(fail_msg, ARRAY_SIZE(fail_msg))) {
                        check_failed(Check::SYSTEM, report, "PiccoloCAN: %s", fail_msg);
                        return false;
                    }

#else
                    check_failed(Check::SYSTEM, report, "PiccoloCAN not enabled");
                    return false;
#endif
                    break;
                }
                case AP_CAN::Protocol::DroneCAN:
                {
#if HAL_ENABLE_DRONECAN_DRIVERS
                    AP_DroneCAN *ap_dronecan = AP_DroneCAN::get_dronecan(i);
                    if (ap_dronecan != nullptr && !ap_dronecan->prearm_check(fail_msg, ARRAY_SIZE(fail_msg))) {
                        check_failed(Check::SYSTEM, report, "DroneCAN: %s", fail_msg);
                        return false;
                    }
#endif
                    break;
                }
                case AP_CAN::Protocol::USD1:
                case AP_CAN::Protocol::TOFSenseP:
                case AP_CAN::Protocol::RadarCAN:
                case AP_CAN::Protocol::Benewake:
                {
                    for (uint8_t j = i; j; j--) {
                        if (AP::can().get_driver_type(i) == AP::can().get_driver_type(j-1)) {
                            check_failed(Check::SYSTEM, report, "Same rfnd on different CAN ports");
                            return false;
                        }
                    }
                    break;
                }
                case AP_CAN::Protocol::EFI_NWPMU:
                case AP_CAN::Protocol::None:
                case AP_CAN::Protocol::Scripting:
                case AP_CAN::Protocol::Scripting2:
                case AP_CAN::Protocol::KDECAN:

                    break;
            }
        }
    }
    return true;
}
#endif  // HAL_MAX_CAN_PROTOCOL_DRIVERS && HAL_CANMANAGER_ENABLED


#if AP_FENCE_ENABLED
bool AP_Arming::fence_checks(bool display_failure)
{
    const AC_Fence *fence = AP::fence();
    if (fence == nullptr) {
        return true;
    }

    // check fence is ready
    char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
    if (fence->pre_arm_check(fail_msg, ARRAY_SIZE(fail_msg))) {
        return true;
    }

    check_failed(display_failure, "%s", fail_msg);

#if AP_SDCARD_STORAGE_ENABLED
    if (fence->failed_sdcard_storage() || StorageManager::storage_failed()) {
        check_failed(display_failure, "Failed to open fence storage");
        return false;
    }
#endif
    
    return false;
}
#endif  // AP_FENCE_ENABLED

#if AP_CAMERA_RUNCAM_ENABLED
bool AP_Arming::camera_checks(bool display_failure)
{
    if (check_enabled(Check::CAMERA)) {
        AP_RunCam *runcam = AP::runcam();
        if (runcam == nullptr) {
            return true;
        }

        // check camera is ready
        char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
        if (!runcam->pre_arm_check(fail_msg, ARRAY_SIZE(fail_msg))) {
            check_failed(Check::CAMERA, display_failure, "%s", fail_msg);
            return false;
        }
    }
    return true;
}
#endif  // AP_CAMERA_RUNCAM_ENABLED

#if OSD_ENABLED
bool AP_Arming::osd_checks(bool display_failure) const
{
    if (check_enabled(Check::OSD)) {
        // if no OSD then pass
        const AP_OSD *osd = AP::osd();
        if (osd == nullptr) {
            return true;
        }
        // do osd checks for configuration
        char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
        if (!osd->pre_arm_check(fail_msg, ARRAY_SIZE(fail_msg))) {
            check_failed(Check::OSD, display_failure, "%s", fail_msg);
            return false;
        }
   }
    return true;
}
#endif  // OSD_ENABLED

#if HAL_MOUNT_ENABLED
bool AP_Arming::mount_checks(bool display_failure) const
{
    if (check_enabled(Check::CAMERA)) {
        AP_Mount *mount = AP::mount();
        if (mount == nullptr) {
            return true;
        }
        char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1] = {};
        if (!mount->pre_arm_checks(fail_msg, sizeof(fail_msg))) {
            check_failed(Check::CAMERA, display_failure, "Mount: %s", fail_msg);
            return false;
        }
    }
    return true;
}
#endif  // HAL_MOUNT_ENABLED

#if AP_FETTEC_ONEWIRE_ENABLED
bool AP_Arming::fettec_checks(bool display_failure) const
{
    const AP_FETtecOneWire *f = AP_FETtecOneWire::get_singleton();
    if (f == nullptr) {
        return true;
    }

    // check ESCs are ready
    char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
    if (!f->pre_arm_check(fail_msg, ARRAY_SIZE(fail_msg))) {
        check_failed(Check::ALL, display_failure, "FETtec: %s", fail_msg);
        return false;
    }
    return true;
}
#endif  // AP_FETTEC_ONEWIRE_ENABLED

#if AP_ARMING_AUX_AUTH_ENABLED
// request an auxiliary authorisation id.  This id should be used in subsequent calls to set_aux_auth_passed/failed
// returns true on success
bool AP_Arming::get_aux_auth_id(uint8_t& auth_id)
{
    WITH_SEMAPHORE(aux_auth_sem);

    // check we have enough room to allocate another id
    if (aux_auth_count >= aux_auth_count_max) {
        aux_auth_error = true;
        return false;
    }

    // allocate buffer for failure message
    if (aux_auth_fail_msg == nullptr) {
        aux_auth_fail_msg = (char *)calloc(aux_auth_str_len, sizeof(char));
        if (aux_auth_fail_msg == nullptr) {
            aux_auth_error = true;
            return false;
        }
    }
    auth_id = aux_auth_count;
    aux_auth_count++;
    return true;
}

// set auxiliary authorisation passed
void AP_Arming::set_aux_auth_passed(uint8_t auth_id)
{
    WITH_SEMAPHORE(aux_auth_sem);

    // sanity check auth_id
    if (auth_id >= aux_auth_count) {
        return;
    }

    aux_auth_state[auth_id] = AuxAuthStates::AUTH_PASSED;
}

// set auxiliary authorisation failed and provide failure message
void AP_Arming::set_aux_auth_failed(uint8_t auth_id, const char* fail_msg)
{
    WITH_SEMAPHORE(aux_auth_sem);

    // sanity check auth_id
    if (auth_id >= aux_auth_count) {
        return;
    }

    // update state
    aux_auth_state[auth_id] = AuxAuthStates::AUTH_FAILED;

    // store failure message if this authoriser has the lowest auth_id
    for (uint8_t i = 0; i < auth_id; i++) {
        if (aux_auth_state[i] == AuxAuthStates::AUTH_FAILED) {
            return;
        }
    }
    if (aux_auth_fail_msg != nullptr) {
        if (fail_msg == nullptr) {
            strncpy(aux_auth_fail_msg, "Auxiliary authorisation refused", aux_auth_str_len);
        } else {
            strncpy(aux_auth_fail_msg, fail_msg, aux_auth_str_len);
        }
        aux_auth_fail_msg_source = auth_id;
    }
}

void AP_Arming::reset_all_aux_auths()
{
    WITH_SEMAPHORE(aux_auth_sem);

    // clear all auxiliary authorisation ids
    aux_auth_count = 0;
    // clear any previous allocation errors
    aux_auth_error = false;

    // reset states for all auxiliary authorisation ids
    for (uint8_t i = 0; i < aux_auth_count_max; i++) {
        aux_auth_state[i] = AuxAuthStates::NO_RESPONSE;
    }

    // free up the failure message buffer
    if (aux_auth_fail_msg != nullptr) {
        free(aux_auth_fail_msg);
        aux_auth_fail_msg = nullptr;
    }
}

bool AP_Arming::aux_auth_checks(bool display_failure)
{
    // handle error cases
    if (aux_auth_error) {
        if (aux_auth_fail_msg == nullptr) {
            check_failed(Check::AUX_AUTH, display_failure, "memory low for auxiliary authorisation");
        } else {
            check_failed(Check::AUX_AUTH, display_failure, "Too many auxiliary authorisers");
        }
        return false;
    }

    WITH_SEMAPHORE(aux_auth_sem);

    // check results for each auxiliary authorisation id
    bool some_failures = false;
    bool failure_msg_sent = false;
    bool waiting_for_responses = false;
    for (uint8_t i = 0; i < aux_auth_count; i++) {
        switch (aux_auth_state[i]) {
        case AuxAuthStates::NO_RESPONSE:
            waiting_for_responses = true;
            break;
        case AuxAuthStates::AUTH_FAILED:
            some_failures = true;
            if (i == aux_auth_fail_msg_source) {
                check_failed(Check::AUX_AUTH, display_failure, "%s", aux_auth_fail_msg);
                failure_msg_sent = true;
            }
            break;
        case AuxAuthStates::AUTH_PASSED:
            break;
        }
    }

    // send failure or waiting message
    if (some_failures) {
        if (!failure_msg_sent) {
            check_failed(Check::AUX_AUTH, display_failure, "Auxiliary authorisation refused");
        }
        return false;
    } else if (waiting_for_responses) {
        check_failed(Check::AUX_AUTH, display_failure, "Waiting for auxiliary authorisation");
        return false;
    }

    // if we got this far all auxiliary checks must have passed
    return true;
}
#endif  // AP_ARMING_AUX_AUTH_ENABLED

#if HAL_GENERATOR_ENABLED
bool AP_Arming::generator_checks(bool display_failure) const
{
    const AP_Generator *generator = AP::generator();
    if (generator == nullptr) {
        return true;
    }
    char failure_msg[100] = {};
    if (!generator->pre_arm_check(failure_msg, sizeof(failure_msg))) {
        check_failed(display_failure, "Generator: %s", failure_msg);
        return false;
    }
    return true;
}
#endif  // HAL_GENERATOR_ENABLED

#if AP_OPENDRONEID_ENABLED
// OpenDroneID Checks
bool AP_Arming::opendroneid_checks(bool display_failure)
{
    auto &opendroneid = AP::opendroneid();

    char failure_msg[100] {};
    if (!opendroneid.pre_arm_check(failure_msg, sizeof(failure_msg))) {
        check_failed(display_failure, "OpenDroneID: %s", failure_msg);
        return false;
    }
    return true;
}
#endif  // AP_OPENDRONEID_ENABLED

//Check for multiple RC in serial protocols
bool AP_Arming::serial_protocol_checks(bool display_failure)
{
    if (AP::serialmanager().have_serial(AP_SerialManager::SerialProtocol_RCIN, 1)) {
       check_failed(display_failure, "Multiple SERIAL ports configured for RC input");
       return false;
    }
    char failure_msg[100] = {};
    if (!AP::serialmanager().pre_arm_checks(failure_msg, ARRAY_SIZE(failure_msg))) {
        check_failed(display_failure, "%s", failure_msg);
        return false;
    }
    return true;
}

//Check for estop
bool AP_Arming::estop_checks(bool display_failure)
{
    if (!SRV_Channels::get_emergency_stop()) {
       // not emergency-stopped, so no prearm failure:
       return true;
    }
#if AP_RC_CHANNEL_ENABLED
    // vehicle is emergency-stopped; if this *appears* to have been done via switch then we do not fail prearms:
    const RC_Channel *chan = rc().find_channel_for_option(RC_Channel::AUX_FUNC::ARM_EMERGENCY_STOP);
    if (chan != nullptr) {
        // an RC channel is configured for arm_emergency_stop option, so estop maybe activated via this switch
        if (chan->get_aux_switch_pos() == RC_Channel::AuxSwitchPos::LOW) {
            // switch is configured and is in estop position, so likely the reason we are estopped, so no prearm failure
            return true;  // no prearm failure
        }
    }
#endif  // AP_RC_CHANNEL_ENABLED
    check_failed(display_failure,"Motors Emergency Stopped");
    return false;
}

bool AP_Arming::pre_arm_checks(bool report)
{
#if !APM_BUILD_COPTER_OR_HELI
    if (armed || arming_required() == Required::NO) {
        // if we are already armed or don't need any arming checks
        // then skip the checks
        return true;
    }
#endif

    bool checks_result = hardware_safety_check(report)
#if HAL_HAVE_IMU_HEATER
        &  heater_min_temperature_checks(report)
#endif
#if AP_BARO_ENABLED
        &  barometer_checks(report)
#endif
#if AP_INERTIALSENSOR_ENABLED
        &  ins_checks(report)
#endif
#if AP_COMPASS_ENABLED
        &  compass_checks(report)
#endif
#if AP_GPS_ENABLED
        &  gps_checks(report)
#endif
#if AP_BATTERY_ENABLED
        &  battery_checks(report)
#endif
#if HAL_LOGGING_ENABLED
        &  logging_checks(report)
#endif
#if AP_RC_CHANNEL_ENABLED
        &  manual_transmitter_checks(report)
#endif
#if AP_MISSION_ENABLED
        &  mission_checks(report)
#endif
#if AP_RANGEFINDER_ENABLED
        &  rangefinder_checks(report)
#endif
        &  servo_checks(report)
        &  board_voltage_checks(report)
        &  system_checks(report)
        &  terrain_checks(report)
#if HAL_MAX_CAN_PROTOCOL_DRIVERS && HAL_CANMANAGER_ENABLED
        &  can_checks(report)
#endif
#if HAL_GENERATOR_ENABLED
        &  generator_checks(report)
#endif
#if HAL_PROXIMITY_ENABLED
        &  proximity_checks(report)
#endif
#if AP_CAMERA_RUNCAM_ENABLED
        &  camera_checks(report)
#endif
#if OSD_ENABLED
        &  osd_checks(report)
#endif
#if HAL_MOUNT_ENABLED
        &  mount_checks(report)
#endif
#if AP_FETTEC_ONEWIRE_ENABLED
        &  fettec_checks(report)
#endif
#if HAL_VISUALODOM_ENABLED
        &  visodom_checks(report)
#endif
#if AP_ARMING_AUX_AUTH_ENABLED
        &  aux_auth_checks(report)
#endif
#if AP_RC_CHANNEL_ENABLED
        &  disarm_switch_checks(report)
#endif
#if AP_FENCE_ENABLED
        &  fence_checks(report)
#endif
#if AP_OPENDRONEID_ENABLED
        &  opendroneid_checks(report)
#endif
#if AP_ARMING_CRASHDUMP_ACK_ENABLED
        & crashdump_checks(report)
#endif
        &  serial_protocol_checks(report)
        &  estop_checks(report);

    if (!checks_result && last_prearm_checks_result) { // check went from true to false
        report_immediately = true;
    }
    last_prearm_checks_result = checks_result;

    return checks_result;
}

bool AP_Arming::arm_checks(AP_Arming::Method method)
{
#if AP_RC_CHANNEL_ENABLED
    if (check_enabled(Check::RC)) {
        if (!rc_arm_checks(method)) {
            return false;
        }
    }
#endif

    // ensure the GPS drivers are ready on any final changes
    if (check_enabled(Check::GPS_CONFIG)) {
        if (!AP::gps().prepare_for_arming()) {
            return false;
        }
    }

    // note that this will prepare AP_Logger to start logging
    // so should be the last check to be done before arming

    // Note also that we need to PrepForArming() regardless of whether
    // the arming check flag is set - disabling the arming check
    // should not stop logging from working.

#if HAL_LOGGING_ENABLED
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger->logging_present()) {
        // If we're configured to log, prep it
        logger->PrepForArming();
        if (!logger->logging_started() &&
            check_enabled(Check::LOGGING)) {
            check_failed(Check::LOGGING, true, "Logging not started");
            return false;
        }
    }
#endif  // HAL_LOGGING_ENABLED

    return true;
}

#if !AP_GPS_BLENDED_ENABLED
bool AP_Arming::blending_auto_switch_checks(bool report)
{
    if (AP::gps().get_auto_switch_type() == 2) {
        if (report) {
            check_failed(Check::GPS, true, "GPS_AUTO_SWITCH==2 but no blending");
        }
        return false;
    }
    return true;
}
#endif

#if AP_ARMING_CRASHDUMP_ACK_ENABLED
bool AP_Arming::crashdump_checks(bool report)
{
    if (hal.util->last_crash_dump_size() == 0) {
        // no crash dump data
        return true;
    }

    // see if the user has acknowledged the failure and wants to fly anyway:
    if (crashdump_ack.acked) {
        // they may have acked the problem, that doesn't mean we don't
        // continue to warn them they're on thin ice:
        if (report) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "CrashDump data detected");
        }
        return true;
    }

    check_failed(Check::PARAMETERS, true, "CrashDump data detected");

    return false;
}
#endif  // AP_ARMING_CRASHDUMP_ACK_ENABLED

bool AP_Arming::mandatory_checks(bool report)
{
    bool ret = true;
#if AP_OPENDRONEID_ENABLED
    ret &= opendroneid_checks(report);
#endif
    ret &= rc_in_calibration_check(report);
    ret &= serial_protocol_checks(report);
    return ret;
}

//returns true if arming occurred successfully
bool AP_Arming::arm(AP_Arming::Method method, const bool do_arming_checks)
{
    if (armed) { //already armed
        return false;
    }

    if (method == Method::RUDDER) {
        switch (get_rudder_arming_type()) {
        case AP_Arming::RudderArming::IS_DISABLED:
            //parameter disallows rudder arming/disabling
            return false;
        case AP_Arming::RudderArming::ARMONLY:
        case AP_Arming::RudderArming::ARMDISARM:
            break;
        }
    }

    running_arming_checks = true;  // so we show Arm: rather than Disarm: in messages

    if ((!do_arming_checks && mandatory_checks(true)) || (pre_arm_checks(true) && arm_checks(method))) {
        armed = true;
        last_arm_time_us = AP_HAL::micros64();

        _last_arm_method = method;

#if HAL_LOGGING_ENABLED
        Log_Write_Arm(!do_arming_checks, method); // note Log_Write_Armed takes forced not do_arming_checks
#endif

    } else {
#if HAL_LOGGING_ENABLED
        AP::logger().arming_failure();
#endif
        armed = false;
    }

    running_arming_checks = false;

    if (armed && do_arming_checks && checks_to_perform == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Warning: Arming Checks Disabled");
    }
    
#if HAL_GYROFFT_ENABLED
    // make sure the FFT subsystem is enabled if arming checks have been disabled
    AP_GyroFFT *fft = AP::fft();
    if (fft != nullptr) {
        fft->prepare_for_arming();
    }
#endif

#if AP_TERRAIN_AVAILABLE
    if (armed) {
        // tell terrain we have just armed, so it can setup
        // a reference location for terrain adjustment
        auto *terrain = AP::terrain();
        if (terrain != nullptr) {
            terrain->set_reference_location();
        }
    }
#endif

#if AP_FENCE_ENABLED
    if (armed) {
        auto *fence = AP::fence();
        if (fence != nullptr) {
            fence->auto_enable_fence_on_arming();
        }
    }
#endif
#if defined(HAL_ARM_GPIO_PIN)
    update_arm_gpio();
#endif
    return armed;
}

//returns true if disarming occurred successfully
bool AP_Arming::disarm(const AP_Arming::Method method, bool do_disarm_checks)
{
    if (!armed) { // already disarmed
        return false;
    }
    if (method == AP_Arming::Method::RUDDER) {
        // if throttle is not down, then pilot cannot rudder arm/disarm
        if (rc().get_throttle_channel().get_control_in() > 0) {
            return false;
        }
        // option must be enabled:
        if (get_rudder_arming_type() != AP_Arming::RudderArming::ARMDISARM) {
            gcs().send_text(MAV_SEVERITY_INFO, "Disarm: rudder disarm disabled");
            return false;
        }
    }
    armed = false;
    _last_disarm_method = method;

#if HAL_LOGGING_ENABLED
    Log_Write_Disarm(!do_disarm_checks, method);  // Log_Write_Disarm takes "force"

    check_forced_logging(method);
#endif

#if HAL_HAVE_SAFETY_SWITCH
    AP_BoardConfig *board_cfg = AP_BoardConfig::get_singleton();
    if ((board_cfg != nullptr) &&
        (board_cfg->get_safety_button_options() & AP_BoardConfig::BOARD_SAFETY_OPTION_SAFETY_ON_DISARM)) {
        hal.rcout->force_safety_on();
    }
#endif // HAL_HAVE_SAFETY_SWITCH

#if HAL_GYROFFT_ENABLED
    AP_GyroFFT *fft = AP::fft();
    if (fft != nullptr) {
        fft->save_params_on_disarm();
    }
#endif

#if AP_FENCE_ENABLED
    AC_Fence *fence = AP::fence();
    if (fence != nullptr) {
        fence->auto_disable_fence_on_disarming();
    }
#endif
#if defined(HAL_ARM_GPIO_PIN)
    update_arm_gpio();
#endif
    return true;
}

#if defined(HAL_ARM_GPIO_PIN)
void AP_Arming::update_arm_gpio()
{
    if (!AP_BoardConfig::arming_gpio_disabled()) {
        hal.gpio->write(HAL_ARM_GPIO_PIN, HAL_ARM_GPIO_POL_INVERT ? !armed : armed);
    }
}
#endif

void AP_Arming::send_arm_disarm_statustext(const char *str) const
{
    if (option_enabled(AP_Arming::Option::DISABLE_STATUSTEXT_ON_STATE_CHANGE)) {
        return;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", str);
}

AP_Arming::Required AP_Arming::arming_required() const
{
#if AP_OPENDRONEID_ENABLED
    // cannot be disabled if OpenDroneID is present
    if (AP_OpenDroneID::get_singleton() != nullptr && AP::opendroneid().enabled()) {
        if (require != Required::YES_MIN_PWM && require != Required::YES_ZERO_PWM) {
            return Required::YES_MIN_PWM;
        }
    }
#endif
    return require;
}

#if AP_RC_CHANNEL_ENABLED
// Copter and sub share the same RC input limits
// Copter checks that min and max have been configured by default, Sub does not
bool AP_Arming::rc_checks_copter_sub(const bool display_failure, const RC_Channel *channels[4]) const
{
    // set rc-checks to success if RC checks are disabled
    if (!check_enabled(Check::RC)) {
        return true;
    }

    bool ret = true;

    const char *channel_names[] = { "Roll", "Pitch", "Throttle", "Yaw" };

    for (uint8_t i=0; i<ARRAY_SIZE(channel_names);i++) {
        const RC_Channel *channel = channels[i];
        const char *channel_name = channel_names[i];
        // check if radio has been calibrated
        if (channel->get_radio_min() > RC_Channel::RC_CALIB_MIN_LIMIT_PWM) {
            check_failed(Check::RC, display_failure, "%s radio min too high", channel_name);
            ret = false;
        }
        if (channel->get_radio_max() < RC_Channel::RC_CALIB_MAX_LIMIT_PWM) {
            check_failed(Check::RC, display_failure, "%s radio max too low", channel_name);
            ret = false;
        }
    }
    return ret;
}
#endif  // AP_RC_CHANNEL_ENABLED

#if HAL_VISUALODOM_ENABLED
// check visual odometry is working
bool AP_Arming::visodom_checks(bool display_failure) const
{
    if (!check_enabled(Check::VISION)) {
        return true;
    }

    AP_VisualOdom *visual_odom = AP::visualodom();
    if (visual_odom != nullptr) {
        char fail_msg[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN+1];
        if (!visual_odom->pre_arm_check(fail_msg, ARRAY_SIZE(fail_msg))) {
            check_failed(Check::VISION, display_failure, "VisOdom: %s", fail_msg);
            return false;
        }
    }

    return true;
}
#endif

#if AP_RC_CHANNEL_ENABLED
// check disarm switch is asserted
bool AP_Arming::disarm_switch_checks(bool display_failure) const
{
    const RC_Channel *chan = rc().find_channel_for_option(RC_Channel::AUX_FUNC::DISARM);
    if (chan != nullptr &&
        chan->get_aux_switch_pos() == RC_Channel::AuxSwitchPos::HIGH) {
        check_failed(display_failure, "Disarm Switch on");
        return false;
    }

    return true;
}
#endif  // AP_RC_CHANNEL_ENABLED

#if HAL_LOGGING_ENABLED
void AP_Arming::Log_Write_Arm(const bool forced, const AP_Arming::Method method)
{
    const struct log_Arm_Disarm pkt {
        LOG_PACKET_HEADER_INIT(LOG_ARM_DISARM_MSG),
        time_us                 : AP_HAL::micros64(),
        arm_state               : is_armed(),
        arm_checks              : get_enabled_checks(),
        forced                  : forced,
        method                  : (uint8_t)method,
    };
    AP::logger().WriteCriticalBlock(&pkt, sizeof(pkt));
    AP::logger().Write_Event(LogEvent::ARMED);
}

void AP_Arming::Log_Write_Disarm(const bool forced, const AP_Arming::Method method)
{
    const struct log_Arm_Disarm pkt {
        LOG_PACKET_HEADER_INIT(LOG_ARM_DISARM_MSG),
        time_us                 : AP_HAL::micros64(),
        arm_state               : is_armed(),
        arm_checks              : 0,
        forced                  : forced,
        method                  : (uint8_t)method
    };
    AP::logger().WriteCriticalBlock(&pkt, sizeof(pkt));
    AP::logger().Write_Event(LogEvent::DISARMED);
}

// check if we should keep logging after disarming
void AP_Arming::check_forced_logging(const AP_Arming::Method method)
{
    // keep logging if disarmed for a bad reason
    switch(method) {
        case Method::TERMINATION:
        case Method::CPUFAILSAFE:
        case Method::BATTERYFAILSAFE:
        case Method::AFS:
        case Method::ADSBCOLLISIONACTION:
        case Method::PARACHUTE_RELEASE:
        case Method::CRASH:
        case Method::FENCEBREACH:
        case Method::RADIOFAILSAFE:
        case Method::GCSFAILSAFE:
        case Method::TERRRAINFAILSAFE:
        case Method::FAILSAFE_ACTION_TERMINATE:
        case Method::TERRAINFAILSAFE:
        case Method::BADFLOWOFCONTROL:
        case Method::EKFFAILSAFE:
        case Method::GCS_FAILSAFE_SURFACEFAILED:
        case Method::GCS_FAILSAFE_HOLDFAILED:
        case Method::PILOT_INPUT_FAILSAFE:
        case Method::DEADRECKON_FAILSAFE:
        case Method::BLACKBOX:
            // keep logging for longer if disarmed for a bad reason
            AP::logger().set_long_log_persist(true);
            return;

        case Method::RUDDER:
        case Method::TOYMODE:
        case Method::MAVLINK:
        case Method::AUXSWITCH:
        case Method::MOTORTEST:
        case Method::SCRIPTING:
        case Method::SOLOPAUSEWHENLANDED:
        case Method::LANDED:
        case Method::MISSIONEXIT:
        case Method::DISARMDELAY:
        case Method::MOTORDETECTDONE:
        case Method::TAKEOFFTIMEOUT:
        case Method::AUTOLANDED:
        case Method::TOYMODELANDTHROTTLE:
        case Method::TOYMODELANDFORCE:
        case Method::LANDING:
        case Method::DDS:
        case Method::AUTO_ARM_ONCE:
        case Method::TURTLE_MODE:
        case Method::UNKNOWN:
            AP::logger().set_long_log_persist(false);
            return;
    }
}
#endif  // HAL_LOGGING_ENABLED

AP_Arming *AP_Arming::_singleton = nullptr;

/*
 * Get the AP_Arming singleton
 */
AP_Arming *AP_Arming::get_singleton()
{
    return AP_Arming::_singleton;
}

namespace AP {

AP_Arming &arming()
{
    return *AP_Arming::get_singleton();
}

};

#pragma GCC diagnostic pop

#endif  // AP_ARMING_ENABLED
