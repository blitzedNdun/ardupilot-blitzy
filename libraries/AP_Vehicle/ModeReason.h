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

#pragma once

#include <stdint.h>

/**
 * @brief Enumeration defining reasons for vehicle flight mode transitions
 * 
 * @details The ModeReason enum class provides a comprehensive taxonomy of all possible
 *          reasons that can trigger a flight mode change in ArduPilot autonomous vehicles.
 *          This enumeration is critical for understanding why a vehicle changed modes,
 *          enabling proper diagnostics, telemetry reporting, and failsafe analysis.
 * 
 *          The enum is used throughout the ArduPilot system by:
 *          - Mode controller implementations to record transition triggers
 *          - Failsafe systems to document automatic mode changes
 *          - Telemetry systems for ground control station reporting
 *          - Data logging for post-flight analysis and debugging
 *          - Mission planning systems for autonomous operations
 * 
 * @note The enum uses uint8_t as backing type for memory efficiency in embedded systems.
 *       This limits the total number of reasons to 256, which is sufficient for current
 *       and projected future requirements while minimizing memory footprint in telemetry
 *       messages and log entries.
 * 
 * @note Integration with telemetry: All mode changes are automatically logged with their
 *       associated ModeReason value in the MODE messages of ArduPilot's DataFlash logging
 *       system, enabling comprehensive post-flight analysis of mode transition behavior.
 * 
 * @note Cross-vehicle compatibility: This enum is shared across all vehicle types
 *       (Copter, Plane, Rover, Sub, Tracker) with vehicle-specific reasons included
 *       to maintain a unified mode transition taxonomy.
 * 
 * Usage Examples:
 * @code
 * // Typical usage in mode controller
 * if (!set_mode(Mode::RTL, ModeReason::BATTERY_FAILSAFE)) {
 *     // Handle mode change failure
 *     gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to switch to RTL");
 * }
 * 
 * // Usage in failsafe system
 * void AP_Vehicle::battery_failsafe(bool low_battery) {
 *     if (low_battery && !failsafe.battery) {
 *         set_mode(get_RTL_mode(), ModeReason::BATTERY_FAILSAFE);
 *         failsafe.battery = true;
 *     }
 * }
 * 
 * // Usage in telemetry reporting
 * void GCS_MAVLINK::send_sys_status() {
 *     // Include mode reason in status reporting
 *     mavlink_msg_sys_status_pack(get_mode_reason_for_telemetry());
 * }
 * @endcode
 * 
 * @see AP_Vehicle::set_mode() for mode transition implementation
 * @see Copter::set_mode() for multirotor-specific mode handling
 * @see Plane::set_mode() for fixed-wing mode management
 * @see libraries/AP_Logger/LogStructure.h for MODE message logging
 * @see libraries/GCS_MAVLink/ for telemetry integration
 */
enum class ModeReason : uint8_t {
    /**
     * @brief Default/unspecified reason for mode change
     * @details Used when the specific reason for mode transition is not determined
     *          or not applicable. This should be avoided in production code in favor
     *          of more specific reason codes that aid in diagnostics and analysis.
     */
    UNKNOWN = 0,

    /**
     * @brief Mode change initiated by RC (radio control) transmitter input
     * @details Triggered when pilot manually changes flight mode using mode switch
     *          on RC transmitter. This includes multi-position switches, auxiliary
     *          function triggers, and direct mode selection commands.
     * @note This is the most common reason during manual flight operations
     */
    RC_COMMAND = 1,

    /**
     * @brief Mode change commanded by Ground Control Station (GCS)
     * @details Initiated through MAVLink SET_MODE commands from mission planning
     *          software such as Mission Planner, QGroundControl, or custom GCS
     *          applications. Includes both manual operator commands and automated
     *          mission planning software requests.
     */
    GCS_COMMAND = 2,

    /**
     * @brief Automatic mode change due to radio control signal loss
     * @details Triggered when RC receiver loses signal from transmitter for longer
     *          than configured timeout period (typically 1-3 seconds). Failsafe
     *          action depends on vehicle type and FS_SHORT_ACTN/FS_LONG_ACTN parameters.
     * @see libraries/SRV_Channel/SRV_Channel.cpp for RC failsafe implementation
     */
    RADIO_FAILSAFE = 3,

    /**
     * @brief Automatic mode change due to low battery condition
     * @details Triggered when battery voltage drops below critical threshold or
     *          remaining capacity falls below configured minimum. Usually initiates
     *          Return-to-Launch (RTL) or emergency landing procedures to prevent
     *          total power loss during flight.
     * @see libraries/AP_BattMonitor/ for battery monitoring implementation
     */
    BATTERY_FAILSAFE = 4,

    /**
     * @brief Automatic mode change due to Ground Control Station communication loss
     * @details Activated when MAVLink heartbeat messages from GCS are not received
     *          for configured timeout period (default 5 seconds). Typically triggers
     *          RTL or mission continuation depending on FS_GCS_ENABLE parameter.
     */
    GCS_FAILSAFE = 5,

    /**
     * @brief Automatic mode change due to Extended Kalman Filter health failure
     * @details Triggered when navigation filter detects inconsistent sensor data,
     *          high position/velocity variance, or other conditions indicating
     *          unreliable state estimation. Critical for preventing navigation
     *          failures and potential flyaways.
     * @see libraries/AP_NavEKF2/ and libraries/AP_NavEKF3/ for EKF implementation
     */
    EKF_FAILSAFE = 6,

    /**
     * @brief Automatic mode change due to GPS position discontinuity
     * @details Triggered when GPS position jumps unexpectedly, indicating potential
     *          GPS receiver malfunction, signal interference, or spoofing. Distinct
     *          from complete GPS loss, this handles sudden position errors.
     */
    GPS_GLITCH = 7,

    /**
     * @brief Mode change at completion of autonomous mission
     * @details Automatically triggered when vehicle reaches final waypoint in
     *          autonomous mission. Typical behavior is to switch to RTL mode or
     *          loiter at final position, depending on mission configuration.
     * @see libraries/AP_Mission/ for mission execution logic
     */
    MISSION_END = 8,

    /**
     * @brief Mode change to escape from throttle-based landing detection
     * @details Used in multirotor vehicles when throttle-based landing detection
     *          is active but pilot applies significant throttle input, indicating
     *          intention to abort landing and resume flight operations.
     */
    THROTTLE_LAND_ESCAPE = 9,

    /**
     * @brief Automatic mode change due to geofence boundary violation
     * @details Triggered when vehicle crosses configured geofence boundaries,
     *          either inclusion zones (areas where flight is allowed) or exclusion
     *          zones (areas to avoid). Response typically includes RTL or guided
     *          return to safe area.
     * @see libraries/AC_Fence/ for geofence implementation
     */
    FENCE_BREACHED = 10,

    /**
     * @brief Automatic mode change due to terrain following failure
     * @details Activated when terrain following system encounters errors such as
     *          missing terrain data, rangefinder failure, or inability to maintain
     *          safe terrain clearance. Triggers fallback to non-terrain modes.
     * @see libraries/AP_Terrain/ for terrain database implementation
     */
    TERRAIN_FAILSAFE = 11,

    /**
     * @brief Mode change due to brake timeout in multirotor operations
     * @details Triggered when brake mode exceeds maximum configured duration,
     *          typically switching to stabilized hover or position hold to prevent
     *          indefinite brake mode operation that could drain battery.
     */
    BRAKE_TIMEOUT = 12,

    /**
     * @brief Mode change after completion of aerobatic flip maneuver
     * @details Used in multirotor vehicles when flip mode completes its programmed
     *          aerobatic sequence and returns to normal flight operations, usually
     *          switching back to stabilize or altitude hold mode.
     */
    FLIP_COMPLETE = 13,

    /**
     * @brief Mode change initiated by obstacle avoidance system
     * @details Triggered when collision avoidance algorithms detect imminent
     *          obstacle collision and initiate emergency avoidance maneuvers.
     *          May switch to guided mode for computer-controlled avoidance.
     * @see libraries/AC_Avoidance/ for obstacle avoidance implementation
     */
    AVOIDANCE = 14,

    /**
     * @brief Mode change during recovery from obstacle avoidance maneuver
     * @details Used when obstacle avoidance system determines that immediate
     *          threat has passed and vehicle can return to normal operations
     *          or previous flight mode after completing avoidance actions.
     */
    AVOIDANCE_RECOVERY = 15,

    /**
     * @brief Mode change after completion of throw-to-launch sequence
     * @details Specific to multirotor throw mode where vehicle detects successful
     *          hand launch and transitions to normal flight operations, typically
     *          stabilize or altitude hold mode for continued manual control.
     */
    THROW_COMPLETE = 16,

    /**
     * @brief Emergency mode change for immediate flight termination
     * @details Used for critical safety situations requiring immediate cessation
     *          of flight operations. Typically disarms motors or activates emergency
     *          systems like parachutes. Reserved for extreme safety scenarios.
     * @note This is distinct from normal landing procedures and indicates emergency
     */
    TERMINATE = 17,

    /**
     * @brief Mode change for toy/demonstration flight modes
     * @details Used for specialized flight modes designed for entertainment,
     *          demonstration, or training purposes that may have simplified
     *          controls or restricted capabilities compared to normal operations.
     */
    TOY_MODE = 18,

    /**
     * @brief Automatic mode change due to crash detection
     * @details Triggered when crash detection algorithms determine that vehicle
     *          has impacted ground or obstacle. Typically disarms motors and
     *          activates emergency procedures to prevent further damage or injury.
     * @see libraries/AP_ADSB/ for collision detection systems
     */
    CRASH_FAILSAFE = 19,

    /**
     * @brief Mode change in soaring flight when motor operation detected during thermal flight
     * @details Specific to glider/soaring aircraft using FBW_B mode. Triggered when
     *          motor starts running during thermal soaring, indicating need to switch
     *          flight modes for powered flight operations.
     */
    SOARING_FBW_B_WITH_MOTOR_RUNNING = 20,

    /**
     * @brief Mode change when thermal updraft detected during soaring operations
     * @details Used in glider aircraft when soaring algorithms detect thermal
     *          activity and automatically switch to thermal exploitation mode
     *          to gain altitude from natural atmospheric updrafts.
     */
    SOARING_THERMAL_DETECTED = 21,

    /**
     * @brief Mode change when thermal soaring conditions deteriorate
     * @details Triggered when thermal strength decreases below useful threshold
     *          or thermal location becomes unreliable, requiring switch to different
     *          soaring strategy or powered flight mode.
     */
    SOARING_THERMAL_ESTIMATE_DETERIORATED = 22,

    /**
     * @brief Mode change due to failed VTOL transition attempt
     * @details Specific to VTOL aircraft when transition between vertical and
     *          horizontal flight modes fails. Triggers fallback to safe flight
     *          mode appropriate for current flight phase and vehicle configuration.
     */
    VTOL_FAILED_TRANSITION = 23,

    /**
     * @brief Mode change due to failed VTOL takeoff sequence
     * @details Triggered when VTOL takeoff mode encounters problems during
     *          vertical takeoff phase, such as insufficient thrust, motor failure,
     *          or inability to achieve stable hover before transition.
     */
    VTOL_FAILED_TAKEOFF = 24,

    /**
     * @brief General failsafe condition not covered by specific categories
     * @details Used for failsafe conditions that don't fit other specific reason
     *          codes. Preference should be given to more specific failsafe reasons
     *          when available to aid in diagnostics and system analysis.
     * @note Avoid using this generic reason when more specific options exist
     */
    FAILSAFE = 25,

    /**
     * @brief Mode change during vehicle initialization sequence
     * @details Used when vehicle is initialized and enters its initial flight mode
     *          after successful startup, parameter loading, and pre-arm checks.
     *          Typically transitions to manual or stabilized mode for pilot control.
     */
    INITIALISED = 26,

    /**
     * @brief Mode change after completing surface operation in submarine vehicles
     * @details Specific to submarine vehicles (ArduSub) when surface operation
     *          mode completes and vehicle is ready to transition to normal
     *          underwater operations or return to manual control.
     */
    SURFACE_COMPLETE = 27,

    /**
     * @brief Mode change due to depth sensor malfunction in submarine vehicles
     * @details Triggered in submarine vehicles when depth measurement becomes
     *          unreliable or unavailable, requiring fallback to depth-independent
     *          control modes to prevent uncontrolled depth changes.
     */
    BAD_DEPTH = 28,

    /**
     * @brief Emergency mode change due to water ingress detection
     * @details Specific to submarine vehicles when leak detection sensors
     *          indicate water ingress in critical compartments. Triggers
     *          emergency surface procedures to prevent vehicle loss.
     */
    LEAK_FAILSAFE = 29,

    /**
     * @brief Mode change for servo/actuator testing operations
     * @details Used when entering servo test mode for ground-based actuator
     *          testing and calibration. Allows individual control of servos
     *          and motors for maintenance and setup procedures.
     */
    SERVOTEST = 30,

    /**
     * @brief Mode change during system startup sequence
     * @details Used during initial vehicle startup when transitioning through
     *          various initialization phases. Distinct from INITIALISED as it
     *          covers intermediate startup states before full operation.
     */
    STARTUP = 31,

    /**
     * @brief Mode change initiated by Lua scripting system
     * @details Triggered when custom Lua scripts request flight mode changes
     *          through the AP_Scripting interface. Enables custom autonomous
     *          behaviors and mission logic implemented in user scripts.
     * @see libraries/AP_Scripting/ for scripting system implementation
     */
    SCRIPTING = 32,

    /**
     * @brief Mode change when requested mode is not available
     * @details Used when a mode change is requested but the target mode is
     *          not available due to missing sensors, configuration issues,
     *          or vehicle state restrictions. Triggers fallback to safe mode.
     */
    UNAVAILABLE = 33,

    /**
     * @brief Mode change to initiate autorotation emergency landing
     * @details Specific to helicopter vehicles when autorotation mode is
     *          activated for engine-off emergency landings. Uses rotor
     *          autorotation to maintain control during unpowered descent.
     */
    AUTOROTATION_START = 34,

    /**
     * @brief Mode change to abort autorotation and restore powered flight
     * @details Used in helicopter vehicles when autorotation sequence needs
     *          to be aborted and normal powered flight restored, typically
     *          due to engine recovery or pilot intervention.
     */
    AUTOROTATION_BAILOUT = 35,

    /**
     * @brief Mode change when soaring altitude exceeds safe limits
     * @details Triggered in soaring aircraft when altitude gains from thermal
     *          activity exceed configured maximum altitude limits, requiring
     *          switch to altitude-limiting flight mode or controlled descent.
     */
    SOARING_ALT_TOO_HIGH = 36,

    /**
     * @brief Mode change when soaring altitude drops below minimum threshold
     * @details Used in soaring aircraft when altitude decreases below minimum
     *          safe level for continued soaring operations, typically switching
     *          to powered flight or alternative soaring strategy.
     */
    SOARING_ALT_TOO_LOW = 37,

    /**
     * @brief Mode change when soaring drift exceeds acceptable limits
     * @details Triggered when soaring aircraft drifts too far from intended
     *          course or thermal location, requiring mode change to return
     *          to planned flight path or abandon current thermal.
     */
    SOARING_DRIFT_EXCEEDED = 38,

    /**
     * @brief Mode change from RTL completion to VTOL-specific landing sequence
     * @details Used in VTOL aircraft when Return-to-Launch reaches home location
     *          and needs to switch to VTOL-specific landing approach rather than
     *          fixed-wing landing pattern.
     */
    RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL = 39,

    /**
     * @brief Mode change from RTL completion to fixed-wing automatic landing
     * @details Triggered when RTL mode reaches home location and switches to
     *          fixed-wing automatic landing sequence with approach patterns
     *          and flare maneuvers appropriate for runway landings.
     */
    RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND = 40,

    /**
     * @brief Mode change initiated by mission command
     * @details Triggered when autonomous mission waypoint contains explicit
     *          mode change command (MAV_CMD_DO_SET_MODE), allowing missions
     *          to orchestrate complex flight sequences with mode transitions.
     */
    MISSION_CMD = 41,

    /**
     * @brief Mode change commanded through FrSky telemetry protocol
     * @details Initiated through FrSky telemetry system commands, typically
     *          from compatible RC transmitters with telemetry capability
     *          or ground-based FrSky telemetry interfaces.
     */
    FRSKY_COMMAND = 42,

    /**
     * @brief Mode change to return to previous mode after geofence recovery
     * @details Used when geofence breach has been resolved and vehicle can
     *          safely return to the flight mode that was active before the
     *          geofence violation triggered emergency procedures.
     */
    FENCE_RETURN_PREVIOUS_MODE = 43,

    /**
     * @brief Mode change to QRTL instead of standard RTL in VTOL aircraft
     * @details Specific to VTOL aircraft when conditions require vertical
     *          takeoff/landing RTL mode (QRTL) instead of conventional fixed-wing
     *          RTL, typically due to space constraints or landing site requirements.
     */
    QRTL_INSTEAD_OF_RTL = 44,

    /**
     * @brief Mode change when exiting AUTO_RTL to different mode
     * @details Used when automatic RTL sequence is interrupted or completed
     *          and vehicle transitions to different operational mode rather
     *          than standard landing or loiter.
     */
    AUTO_RTL_EXIT = 45,

    /**
     * @brief Mode change when loiter altitude reached, switching to QLAND
     * @details Triggered in VTOL aircraft when altitude-dependent loiter
     *          operation reaches target altitude and switches to vertical
     *          landing mode (QLAND) for final approach.
     */
    LOITER_ALT_REACHED_QLAND = 46,

    /**
     * @brief Mode change to loiter at specific altitude in VTOL configuration
     * @details Used in VTOL aircraft when switching to altitude-specific
     *          loiter operation while in vertical takeoff/landing configuration,
     *          maintaining position and altitude for mission requirements.
     */
    LOITER_ALT_IN_VTOL = 47,

    /**
     * @brief Mode change when recovering from radio control failsafe
     * @details Triggered when RC signal is restored after radio failsafe
     *          condition, allowing return to manual control or previously
     *          active flight mode before failsafe activation.
     */
    RADIO_FAILSAFE_RECOVERY = 48,

    /**
     * @brief Mode change to QLAND instead of standard RTL
     * @details Used in VTOL aircraft when conditions require vertical landing
     *          mode (QLAND) instead of conventional RTL approach, typically
     *          for confined landing areas or emergency situations.
     */
    QLAND_INSTEAD_OF_RTL = 49,

    /**
     * @brief Mode change due to dead reckoning navigation failsafe
     * @details Triggered when GPS-denied navigation using dead reckoning
     *          becomes unreliable or exceeds configured uncertainty limits,
     *          requiring fallback to GPS-dependent or manual flight modes.
     */
    DEADRECKON_FAILSAFE = 50,

    /**
     * @brief Mode change due to takeoff mode failsafe condition
     * @details Activated when automatic takeoff mode encounters problems
     *          such as insufficient climb rate, obstacle detection, or
     *          failure to achieve target altitude within timeout period.
     */
    MODE_TAKEOFF_FAILSAFE = 51,

    /**
     * @brief Mode change commanded through DDS (Data Distribution Service)
     * @details Initiated through ROS2/DDS communication interface, enabling
     *          integration with robotic systems and advanced autonomy stacks
     *          that use DDS for inter-process communication.
     * @see libraries/AP_DDS/ for DDS implementation
     */
    DDS_COMMAND = 52,

    /**
     * @brief Mode change triggered by auxiliary function activation
     * @details Triggered when auxiliary RC functions or programmable switches
     *          activate mode changes. Includes custom button assignments and
     *          multi-function switch operations beyond basic mode selection.
     */
    AUX_FUNCTION = 53,

    /**
     * @brief Mode change to fixed-wing automatic landing sequence
     * @details Used when switching to automated fixed-wing landing mode with
     *          approach patterns, flare sequences, and runway alignment for
     *          conventional aircraft landing operations.
     */
    FIXED_WING_AUTOLAND = 54,

    /**
     * @brief Mode change when geofence is re-enabled after temporary disable
     * @details Triggered when geofence system is reactivated after being
     *          temporarily disabled, allowing return to normal fence-protected
     *          operations with appropriate mode selection for current conditions.
     */
    FENCE_REENABLE = 55,
};
