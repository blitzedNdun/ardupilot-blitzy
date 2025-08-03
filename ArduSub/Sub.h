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

/**
 * @file Sub.h
 * @brief ArduSub main submarine autopilot class definition
 * 
 * @details This header defines the primary Sub class which implements the core autopilot
 *          functionality for underwater vehicles. The class inherits from AP_Vehicle
 *          and provides submarine-specific implementations for attitude control,
 *          depth management, buoyancy control, and underwater navigation.
 *          
 *          ArduSub supports multiple flight modes including manual, stabilized,
 *          depth hold, position hold, guided, and fully autonomous operation.
 *          The system integrates with thrusters, cameras, lights, grippers, and
 *          various sensors for comprehensive underwater vehicle control.
 * 
 * @author ArduPilot Development Team
 * @version 4.x
 * @since 3.5
 */

////////////////////////////////////////////////////////////////////////////////
// Header includes
////////////////////////////////////////////////////////////////////////////////

#include <cmath>
#include <stdio.h>
#include <stdarg.h>

#include <AP_HAL/AP_HAL.h>

// Common dependencies
#include <AP_Common/AP_Common.h>
#include <AP_Common/Location.h>
#include <AP_Param/AP_Param.h>
#include <StorageManager/StorageManager.h>
#include <AP_AccelCal/AP_AccelCal.h>                // interface and maths for accelerometer calibration
#include <AP_Math/AP_Math.h>            // ArduPilot Mega Vector/Matrix math Library
#include <AP_Declination/AP_Declination.h>     // ArduPilot Mega Declination Helper Library

// Application dependencies
#include <AP_GPS/AP_GPS.h>             // ArduPilot GPS library
#include <AP_Logger/AP_Logger.h>          // ArduPilot Mega Flash Memory Library
#include <AP_Baro/AP_Baro.h>
#include <AP_Compass/AP_Compass.h>         // ArduPilot Mega Magnetometer Library
#include <AP_InertialSensor/AP_InertialSensor.h>  // ArduPilot Mega Inertial Sensor (accel & gyro) Library
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Mission/AP_Mission.h>         // Mission command library
#include <AC_AttitudeControl/AC_AttitudeControl_Sub.h> // Attitude control library
#include <AC_AttitudeControl/AC_PosControl.h>      // Position control library
#include <AP_Motors/AP_Motors.h>          // AP Motors library
#include <Filter/Filter.h>             // Filter library
#include <AP_Relay/AP_Relay.h>           // APM relay
#include <AP_Mount/AP_Mount.h>           // Camera/Antenna mount
#include <AP_Vehicle/AP_Vehicle.h>         // needed for AHRS build
#include <AP_InertialNav/AP_InertialNav.h>     // inertial navigation library
#include <AC_WPNav/AC_WPNav.h>           // Waypoint navigation library
#include <AC_WPNav/AC_Loiter.h>
#include <AC_WPNav/AC_Circle.h>          // circle navigation library
#include <AP_Scheduler/AP_Scheduler.h>       // main loop scheduler
#include <AP_Scheduler/PerfInfo.h>       // loop perf monitoring
#include <AP_BattMonitor/AP_BattMonitor.h>     // Battery monitor library
#include <AP_Terrain/AP_Terrain.h>
#include <AP_JSButton/AP_JSButton.h>   // Joystick/gamepad button function assignment
#include <AP_LeakDetector/AP_LeakDetector.h> // Leak detector
#include <AP_Proximity/AP_Proximity.h>
#include <AP_Rally/AP_Rally.h>
#include <AP_OSD/AP_OSD.h>

// Local modules
#include "defines.h"
#include "config.h"
#include "GCS_MAVLink_Sub.h"
#include "RC_Channel_Sub.h"         // RC Channel Library
#include "Parameters.h"
#include "AP_Arming_Sub.h"
#include "GCS_Sub.h"
#include "mode.h"
#include "script_button.h"


#include <AP_OpticalFlow/AP_OpticalFlow.h>     // Optical Flow library

// libraries which are dependent on #defines in defines.h and/or config.h
#if RCMAP_ENABLED
#include <AP_RCMapper/AP_RCMapper.h>        // RC input mapping library
#endif

#include <AP_RPM/AP_RPM_config.h>

#if AP_RPM_ENABLED
#include <AP_RPM/AP_RPM.h>
#endif

#if AVOIDANCE_ENABLED
#include <AC_Avoidance/AC_Avoid.h>           // Stop at fence library
#endif

#include <AP_Camera/AP_Camera.h>          // Photo or video camera

#if AP_SCRIPTING_ENABLED
#include <AP_Scripting/AP_Scripting.h>
#endif

/**
 * @class Sub
 * @brief Main submarine autopilot class for underwater vehicle control
 * 
 * @details The Sub class is the primary controller for ArduSub underwater vehicles,
 *          inheriting from AP_Vehicle to provide submarine-specific implementations
 *          of autonomous vehicle control. This class orchestrates all submarine
 *          subsystems including 6DOF motor control, depth sensors, leak detection,
 *          buoyancy management, and underwater navigation.
 *          
 *          Key submarine-specific features include:
 *          - 6 degrees of freedom thruster control via AP_Motors6DOF
 *          - Depth hold and surface/bottom detection capabilities  
 *          - Leak detection and internal pressure/temperature monitoring
 *          - Underwater-optimized failsafe systems and recovery procedures
 *          - Integration with ROV peripherals (cameras, lights, grippers)
 *          - Buoyancy-aware attitude and position control algorithms
 *          
 *          The class supports multiple operational modes from manual piloting
 *          to fully autonomous missions, with underwater-specific adaptations
 *          for GPS-denied navigation using visual odometry, acoustic positioning,
 *          and dead reckoning techniques.
 * 
 * @note This class inherits from AP_Vehicle and implements submarine-specific
 *       overrides for vehicle setup, control loops, and safety systems
 * 
 * @warning Improper configuration of buoyancy, thruster mapping, or failsafe
 *          parameters can result in vehicle loss or damage
 * 
 * @see AP_Vehicle Base class providing common autopilot functionality
 * @see AP_Motors6DOF Six degree of freedom motor control for submarines
 * @see Mode Base class for submarine flight mode implementations
 */
class Sub : public AP_Vehicle {
public:
    /** @name Friend Class Declarations
     *  @brief Classes granted access to private Sub members for system integration
     *  @{
     */
    friend class GCS_MAVLINK_Sub;    ///< MAVLink ground control station interface
    friend class GCS_Sub;            ///< Ground control system integration
    friend class Parameters;         ///< Main parameter storage and validation
    friend class ParametersG2;       ///< Extended parameter set for new features
    friend class AP_Arming_Sub;      ///< Submarine-specific pre-arm safety checks
    friend class RC_Channels_Sub;    ///< RC input channel mapping and processing
    friend class RC_Channel_Sub;     ///< Individual RC channel control
    friend class Mode;               ///< Base flight mode class
    friend class ModeManual;         ///< Manual control mode implementation
    friend class ModeStabilize;      ///< Stabilized attitude control mode
    friend class ModeAcro;           ///< Acrobatic/rate control mode
    friend class ModeAlthold;        ///< Depth hold control mode
    friend class ModeSurftrak;       ///< Surface tracking mode with rangefinder
    friend class ModeGuided;         ///< Guided mode for external control
    friend class ModePoshold;        ///< Position hold mode with GPS/visual odometry
    friend class ModeAuto;           ///< Autonomous mission execution mode
    friend class ModeCircle;         ///< Circular navigation pattern mode
    friend class ModeSurface;        ///< Automatic surface ascent mode
    friend class ModeMotordetect;    ///< Motor detection and mapping mode
    /** @} */

    /**
     * @brief Sub class constructor
     * 
     * @details Initializes the submarine autopilot system, setting up default
     *          configurations for underwater vehicle operation. The constructor
     *          establishes initial state for all submarine subsystems including
     *          motor controllers, sensors, and navigation systems.
     *          
     *          Key initialization includes:
     *          - 6DOF motor configuration for submarine control
     *          - Depth sensor and leak detector setup
     *          - Underwater-specific parameter defaults
     *          - Failsafe system initialization
     * 
     * @note Constructor does not perform hardware initialization - this occurs
     *       during the init_ardupilot() sequence
     */
    Sub(void);

protected:
    /**
     * @brief Determines if RC outputs should be zeroed during system reboot
     * 
     * @details Overrides the AP_Vehicle base implementation to ensure submarine
     *          thrusters are automatically disabled during system restart. This
     *          safety measure prevents uncontrolled thruster activation that
     *          could cause the submarine to move unexpectedly during boot.
     * 
     * @return true Always returns true for submarine safety
     * 
     * @note This is a critical safety feature for underwater vehicles where
     *       unexpected thruster activation could cause vehicle loss
     * 
     * @warning Do not modify this behavior without careful consideration of
     *          underwater safety implications
     */
    bool should_zero_rc_outputs_on_reboot() const override { return true; }

private:
    /** @name Core System Components
     *  @brief Essential submarine autopilot subsystems and parameters
     *  @{
     */
    
    /**
     * @brief Aircraft-specific parameters for submarine configuration
     * 
     * @details Contains key vehicle parameters shared across multiple libraries
     *          including motor configuration, frame geometry, and control gains.
     *          These parameters are used by the motor mixing, attitude control,
     *          and navigation libraries to configure submarine-specific behavior.
     */
    AP_MultiCopter aparm;

    /**
     * @brief Primary parameter storage container
     * 
     * @details Main parameter storage class containing all configurable submarine
     *          parameters including PID gains, sensor calibrations, failsafe
     *          thresholds, and operational limits. Parameters are stored in
     *          EEPROM and loaded during system initialization.
     * 
     * @see Parameters.h for complete parameter definitions
     */
    Parameters g;
    
    /**
     * @brief Extended parameter set for advanced features
     * 
     * @details Secondary parameter storage for newer features and capabilities
     *          that don't fit in the original parameter structure. Provides
     *          backward compatibility while allowing system expansion.
     * 
     * @see Parameters.h for extended parameter definitions
     */
    ParametersG2 g2;
    /** @} */

    /** @name Remote Control Input Channels
     *  @brief Primary input control channels for submarine operation
     *  @{
     */
    
    /**
     * @brief Roll control input channel
     * 
     * @details RC channel providing roll attitude commands for submarine
     *          stabilization and maneuvering. In submarine configuration,
     *          roll input typically controls bank angle for turning.
     */
    RC_Channel *channel_roll;
    
    /**
     * @brief Pitch control input channel  
     * 
     * @details RC channel providing pitch attitude commands for submarine
     *          nose up/down control. Critical for depth changes and
     *          underwater maneuvering.
     */
    RC_Channel *channel_pitch;
    
    /**
     * @brief Throttle/depth control input channel
     * 
     * @details RC channel traditionally used for throttle control, in submarines
     *          this typically controls vertical thrust for depth changes.
     *          May also control overall thrust magnitude in some configurations.
     */
    RC_Channel *channel_throttle;
    
    /**
     * @brief Yaw control input channel
     * 
     * @details RC channel providing yaw rate commands for submarine heading
     *          control. Essential for directional control and navigation.
     */
    RC_Channel *channel_yaw;
    
    /**
     * @brief Forward/backward motion control channel
     * 
     * @details Submarine-specific RC channel for forward and reverse thrust
     *          control. Allows independent control of forward motion separate
     *          from attitude control.
     */
    RC_Channel *channel_forward;
    
    /**
     * @brief Lateral/strafe motion control channel
     * 
     * @details Submarine-specific RC channel for left/right lateral thrust
     *          control. Enables sideways movement without changing heading,
     *          useful for precise positioning and docking maneuvers.
     */
    RC_Channel *channel_lateral;
    /** @} */
    
#if AP_SUB_RC_ENABLED  
    /**
     * @brief Flight mode selection array for RC control
     * 
     * @details Array of flight mode parameters allowing pilots to configure
     *          which modes are accessible via RC mode switch. Supports up to
     *          6 different flight modes selectable through RC input.
     */
    AP_Int8 *flight_modes;
    
    /**
     * @brief Maximum number of selectable flight modes
     * 
     * @details Defines the maximum number of flight modes that can be configured
     *          for RC switch selection. Set to 6 to match typical RC switch
     *          configurations.
     */
    const uint8_t num_flight_modes = 6;
#endif

    /** @name Submarine-Specific Safety Systems
     *  @brief Critical safety components for underwater operation
     *  @{
     */
    
    /**
     * @brief Water leak detection system
     * 
     * @details Critical safety system that monitors for water ingress into the
     *          submarine hull. Triggers failsafe actions when leaks are detected
     *          to prevent vehicle loss and potential damage to electronics.
     *          
     *          The leak detector can trigger various responses including:
     *          - Warning messages to pilot
     *          - Automatic surface ascent
     *          - Emergency motor shutdown
     * 
     * @warning Leak detection failure can result in catastrophic vehicle loss
     * 
     * @see AP_LeakDetector for sensor configuration and thresholds
     */
    AP_LeakDetector leak_detector;
    /** @} */

    /**
     * @brief Rangefinder state tracking for submarine depth control
     * 
     * @details Structure containing rangefinder sensor state information used
     *          for precise depth control, surface tracking, and bottom detection.
     *          Essential for submarine operations where GPS altitude is unavailable
     *          and barometric pressure may be unreliable underwater.
     * 
     * @note Rangefinder data is critical for surface tracking mode and precise
     *       depth hold operations
     */
    struct {
        bool enabled;                        ///< True if rangefinder is enabled and configured
        bool alt_healthy;                    ///< True if rangefinder altitude data is reliable
        float alt;                          ///< Tilt-compensated altitude from rangefinder (m)
        float min;                          ///< Minimum reliable rangefinder distance (m)
        float max;                          ///< Maximum reliable rangefinder distance (m)
        uint32_t last_healthy_ms;           ///< Timestamp of last valid rangefinder reading
        float inertial_alt_cm;              ///< Inertial altitude at time of last rangefinder sample (cm)
        float rangefinder_terrain_offset_cm; ///< Terrain height above EKF origin (cm)
        LowPassFilterFloat alt_filt;        ///< Low-pass filter for altitude smoothing
    } rangefinder_state = { false, false, 0, 0, 0, 0, 0, 0 };

#if AP_RPM_ENABLED
    /**
     * @brief RPM sensor for thruster monitoring
     * 
     * @details Optional RPM sensor system for monitoring thruster speed and
     *          performance. Useful for thruster efficiency analysis and
     *          fault detection in underwater applications.
     */
    AP_RPM rpm_sensor;
#endif

    /** @name Mission Management System
     *  @brief Autonomous mission planning and execution
     *  @{
     */
    
    /**
     * @brief Mission planning and execution library
     * 
     * @details Core mission management system providing waypoint navigation,
     *          conditional commands, and autonomous mission execution for submarines.
     *          Configured with submarine-specific callback functions for mission
     *          command processing and verification.
     *          
     *          Supports underwater-specific mission commands including:
     *          - Depth-based waypoints
     *          - Surface/bottom detection
     *          - Loiter patterns at specific depths
     *          - ROV-specific payload operations
     * 
     * @note Mission execution accounts for submarine dynamics and buoyancy
     *       characteristics different from aerial vehicles
     */
    AP_Mission mission{
            FUNCTOR_BIND_MEMBER(&Sub::start_command, bool, const AP_Mission::Mission_Command &),
            FUNCTOR_BIND_MEMBER(&Sub::verify_command_callback, bool, const AP_Mission::Mission_Command &),
            FUNCTOR_BIND_MEMBER(&Sub::exit_mission, void)};
    /** @} */

    /** @name Navigation and Visual Systems
     *  @brief Sensors and systems for underwater navigation
     *  @{
     */
    
#if AP_OPTICALFLOW_ENABLED
    /**
     * @brief Optical flow sensor for visual navigation
     * 
     * @details Optical flow sensor providing visual velocity estimation for
     *          GPS-denied underwater navigation. Critical for position hold
     *          and precise maneuvering in underwater environments where GPS
     *          is unavailable.
     *          
     *          Enables advanced capabilities including:
     *          - Visual position hold without GPS
     *          - Drift compensation in currents
     *          - Precision station-keeping for inspection tasks
     * 
     * @note Optical flow performance depends on lighting conditions and
     *       water clarity in underwater applications
     */
    AP_OpticalFlow optflow;
#endif

#if OSD_ENABLED || OSD_PARAM_ENABLED
    /**
     * @brief On-Screen Display system for pilot interface
     * 
     * @details Provides real-time flight data overlay for FPV camera feeds,
     *          displaying critical submarine status including depth, attitude,
     *          battery status, and navigation information directly on the
     *          pilot's video display.
     */
    AP_OSD osd;
#endif

    /**
     * @brief Timestamp of last EKF yaw reset event
     * 
     * @details Records the system time when the Extended Kalman Filter last
     *          reset its yaw estimate. Used for detecting and handling compass
     *          failures or magnetic interference that can affect submarine
     *          heading accuracy.
     * 
     * @note Yaw resets can indicate compass problems or magnetic interference
     *       common in underwater environments with metal structures
     */
    uint32_t ekfYawReset_ms = 0;
    /** @} */

    /** @name Ground Control System Interface
     *  @brief Communication system for pilot and ground station interaction
     *  @{
     */
    
    /**
     * @brief Ground Control System interface (private instance)
     * 
     * @details Private instance of the GCS interface. Direct access should be
     *          avoided - use the gcs() accessor function instead for proper
     *          encapsulation and future-proofing.
     * 
     * @warning Do not access _gcs directly - use gcs() function
     */
    GCS_Sub _gcs; // avoid using this; use gcs()
    
    /**
     * @brief Ground Control System accessor function
     * 
     * @details Provides controlled access to the GCS interface for MAVLink
     *          communication, telemetry streaming, and command processing.
     *          All GCS interactions should use this accessor.
     * 
     * @return Reference to the GCS_Sub instance
     */
    GCS_Sub &gcs() { return _gcs; }
    /** @} */

    // User variables
#ifdef USERHOOK_VARIABLES
# include USERHOOK_VARIABLES
#endif

    /** @name System State Flags
     *  @brief Critical system status indicators and operational flags
     *  @{
     */
    
    /**
     * @brief Global system state flags for submarine operation
     * 
     * @details Union containing bit-packed system state flags that track critical
     *          operational status throughout the submarine's lifecycle. These flags
     *          control system behavior and indicate current operational state.
     *          
     *          The union allows both individual bit access and bulk operations
     *          on the entire state word for efficient status checking and logging.
     * 
     * @note Changes to these flags can affect vehicle behavior and safety systems
     * @warning Incorrect flag states can lead to unsafe vehicle operation
     */
    union {
        struct {
            uint8_t pre_arm_check       : 1; ///< All pre-arm safety checks completed successfully
            uint8_t logging_started     : 1; ///< Data logging system is active and recording
            uint8_t compass_mot         : 1; ///< Compass-motor interference calibration in progress
            uint8_t motor_test          : 1; ///< Motor test sequence currently executing
            uint8_t initialised         : 1; ///< System initialization completed, ready for operation
            uint8_t gps_base_pos_set    : 1; ///< RTK GPS base position established for precision navigation
            uint8_t at_bottom           : 1; ///< Submarine detected at bottom (surface contact)
            uint8_t at_surface          : 1; ///< Submarine detected at water surface
            uint8_t depth_sensor_present: 1; ///< Depth sensor detected and available during boot
            uint8_t unused1             : 1; ///< Reserved bit for future use (was compass_init_location)
        };
        uint32_t value; ///< Raw 32-bit value for bulk operations and logging
    } ap;
    /** @} */

    /** @name Flight Control State Management
     *  @brief Current and previous flight mode tracking
     *  @{
     */
    
    /**
     * @brief Current active flight control mode
     * 
     * @details Tracks the currently active flight mode controlling submarine
     *          behavior. Modes include MANUAL, STABILIZE, DEPTH_HOLD, POS_HOLD,
     *          AUTO, GUIDED, and other submarine-specific operational modes.
     *          
     *          This variable determines which control algorithms are active
     *          and how pilot inputs are interpreted and processed.
     * 
     * @see Mode::Number for available flight mode enumerations
     */
    Mode::Number control_mode;

    /**
     * @brief Previously active flight control mode
     * 
     * @details Stores the last active flight mode before the current mode change.
     *          Used for mode transition logic, state restoration, and failsafe
     *          recovery procedures that may need to revert to a previous mode.
     * 
     * @note Critical for failsafe recovery and mode transition validation
     */
    Mode::Number prev_control_mode;
    /** @} */

#if RCMAP_ENABLED
    RCMapper rcmap;
#endif

    /** @name Failsafe Safety System
     *  @brief Comprehensive failsafe monitoring and response system
     *  @{
     */
    
    /**
     * @brief Failsafe system state and timing information
     * 
     * @details Critical safety system structure containing failsafe status flags
     *          and timing information for various failure conditions specific to
     *          submarine operation. This system monitors multiple potential failure
     *          modes and triggers appropriate recovery actions to prevent vehicle
     *          loss or damage.
     *          
     *          Submarine-specific failsafes include leak detection, pressure
     *          monitoring, and depth sensor failures that are critical for
     *          underwater vehicle safety and recovery.
     * 
     * @warning Failsafe system malfunction can result in vehicle loss or damage
     * @note All timing values use system millisecond timestamps
     */
    struct {
        uint32_t last_leak_warn_ms;         ///< Timestamp of last leak warning sent to GCS
        uint32_t last_gcs_warn_ms;          ///< Timestamp of last ground control station warning
        uint32_t last_pilot_input_ms;       ///< Timestamp of last received pilot input (MANUAL_CONTROL/RC_CHANNELS_OVERRIDE)
        uint32_t terrain_first_failure_ms;  ///< Timestamp when terrain data first became unavailable
        uint32_t terrain_last_failure_ms;   ///< Timestamp of most recent terrain data failure
        uint32_t last_crash_warn_ms;        ///< Timestamp of last crash detection warning sent to GCS
        uint32_t last_ekf_warn_ms;          ///< Timestamp of last EKF health warning sent to GCS
        
#if AP_SUB_RC_ENABLED
        int8_t radio_counter;               ///< Counter for RC signal quality monitoring iterations
        uint8_t radio               : 1;    ///< Radio communication failsafe status flag
#endif    

        uint8_t pilot_input          : 1;   ///< Pilot input failsafe active (joystick disconnection)
        uint8_t gcs                  : 1;   ///< Ground control station communication failsafe status
        uint8_t ekf                  : 1;   ///< Extended Kalman Filter health failsafe triggered
        uint8_t terrain              : 1;   ///< Terrain data unavailable failsafe status
        uint8_t leak                 : 1;   ///< Water leak detection failsafe (critical for submarines)
        uint8_t internal_pressure    : 1;   ///< Internal pressure threshold exceeded failsafe
        uint8_t internal_temperature : 1;   ///< Internal temperature threshold exceeded failsafe
        uint8_t crash                : 1;   ///< Crash/impact detection failsafe status
        uint8_t sensor_health        : 1;   ///< Sensor health monitoring failsafe (depth sensors in depth modes)
    } failsafe;
    /** @} */

    /**
     * @brief Check if any failsafe condition is currently active
     * 
     * @details Comprehensive failsafe status check that evaluates all monitored
     *          failure conditions to determine if any failsafe is currently
     *          triggered. Used by the main control loop to determine if normal
     *          operation should be suspended in favor of failsafe recovery actions.
     *          
     *          Checks all critical submarine failsafe conditions including:
     *          - Pilot input loss, battery failsafe, GCS communication loss
     *          - Navigation system failures (EKF, terrain data)
     *          - Submarine-specific: leak detection, pressure/temperature
     *          - Physical safety: crash detection, sensor health
     * 
     * @return true if any failsafe condition is active, false if all systems normal
     * 
     * @note This function is called frequently during main loop execution
     * @warning Return value of true indicates immediate attention required
     */
    bool any_failsafe_triggered() const {
        return (
            failsafe.pilot_input
            || battery.has_failsafed()
            || failsafe.gcs
            || failsafe.ekf
            || failsafe.terrain
            || failsafe.leak
            || failsafe.internal_pressure
            || failsafe.internal_temperature
            || failsafe.crash
            || failsafe.sensor_health
        );
    }

    /**
     * @brief Sensor health status for data logging and monitoring
     * 
     * @details Structure containing health status flags for critical sensors
     *          used in submarine operation. These flags are logged for post-flight
     *          analysis and used by the monitoring system to track sensor
     *          reliability and performance over time.
     * 
     * @note Used primarily for logging and health monitoring rather than
     *       real-time control decisions
     */
    struct {
        uint8_t depth       : 1;    ///< Depth sensor health status (critical for submarine depth control)
        uint8_t compass     : 1;    ///< Compass sensor health status (heading accuracy)
    } sensor_health;

    /**
     * @brief Index of barometer sensor used for depth measurement
     * 
     * @details Specifies which barometer sensor instance is configured as the
     *          external water pressure sensor for depth measurement. Critical
     *          for submarine depth control as barometric pressure underwater
     *          directly corresponds to depth below the surface.
     * 
     * @note Typically references an external pressure sensor rated for
     *       underwater operation rather than internal atmospheric sensors
     */
    uint8_t depth_sensor_idx;

    /** @name Submarine Propulsion System
     *  @brief Six degree of freedom motor control for underwater vehicles
     *  @{
     */
    
    /**
     * @brief Six degree of freedom motor controller for submarine propulsion
     * 
     * @details Advanced motor mixing and control system specifically designed
     *          for submarine operation with full 6DOF control capability.
     *          Manages multiple thrusters arranged to provide independent
     *          control of:
     *          - Linear motion: forward/back, left/right, up/down
     *          - Rotational motion: roll, pitch, yaw
     *          
     *          The motor controller handles thruster mixing, individual motor
     *          limits, failure compensation, and dynamic motor allocation
     *          for optimal submarine maneuvering in all axes.
     * 
     * @note 6DOF control enables precise positioning and attitude control
     *       impossible with traditional fixed-wing or multirotor configurations
     * 
     * @see AP_Motors6DOF for thruster configuration and mixing algorithms
     */
    AP_Motors6DOF motors;
    /** @} */

    /** @name Navigation Control Variables
     *  @brief Navigation state tracking and control parameters
     *  @{
     */
    
    /**
     * @brief Pilot yaw override status in circle mode
     * 
     * @details Flag indicating whether the pilot is manually overriding the
     *          automatic yaw control during circle navigation mode. When true,
     *          pilot yaw inputs take precedence over the automatic yaw control
     *          that normally points toward the circle center.
     */
    bool circle_pilot_yaw_override;

    /**
     * @brief Vehicle heading when initially armed
     * 
     * @details Records the submarine's initial compass bearing (in centidegrees)
     *          at the moment of arming. Used as a reference point for various
     *          navigation calculations and relative heading commands during
     *          the mission.
     * 
     * @note Stored in centidegrees (0-35999) for precision
     */
    int32_t initial_armed_bearing;

    /**
     * @brief Maximum loiter duration for mission commands
     * 
     * @details Maximum time (in seconds) the submarine should remain in loiter
     *          mode when executing mission commands. Used by mission scripting
     *          and automated mission execution to limit loiter duration and
     *          prevent indefinite loitering.
     */
    uint16_t loiter_time_max;

    /**
     * @brief Current loiter operation start time
     * 
     * @details Timestamp (in milliseconds) when the current loiter operation
     *          began. Used to calculate elapsed loiter time and determine when
     *          maximum loiter duration has been reached.
     */
    uint32_t loiter_time;

    /**
     * @brief Maximum navigation command delay duration
     * 
     * @details Maximum time (in milliseconds) to delay execution of the next
     *          navigation command. Used for mission timing and synchronized
     *          operations where precise timing between waypoints is required.
     */
    uint32_t nav_delay_time_max_ms;

    /**
     * @brief Navigation delay start timestamp
     * 
     * @details Timestamp (in milliseconds) when the current navigation delay
     *          period began. Used in conjunction with nav_delay_time_max_ms
     *          to determine when the delay period has elapsed.
     */
    uint32_t nav_delay_time_start_ms;
    /** @} */

    /** @name Power Management System
     *  @brief Battery monitoring and power management for submarine operation
     *  @{
     */
    
    /**
     * @brief Battery monitoring and failsafe system
     * 
     * @details Comprehensive battery monitoring system configured for submarine
     *          operation with current logging enabled and submarine-specific
     *          failsafe handling. Monitors battery voltage, current consumption,
     *          and remaining capacity to ensure safe operation and prevent
     *          power-related vehicle loss.
     *          
     *          Features include:
     *          - Multiple battery support with individual monitoring
     *          - Configurable low voltage and critical battery failsafes
     *          - Current consumption logging for power analysis
     *          - Integration with submarine failsafe priority system
     * 
     * @note Battery management is critical for submarines due to limited
     *       surface recovery options if power is lost underwater
     * 
     * @warning Low battery conditions can be catastrophic for submarines
     *          operating at depth with limited emergency ascent capability
     */
    AP_BattMonitor battery{MASK_LOG_CURRENT,
                           FUNCTOR_BIND_MEMBER(&Sub::handle_battery_failsafe, void, const char*, const int8_t),
                           _failsafe_priorities};
    /** @} */

    /** @name Vehicle Safety and Arming System
     *  @brief Pre-flight safety checks and arming control
     *  @{
     */
    
    /**
     * @brief Submarine-specific arming and safety check system
     * 
     * @details Specialized arming system that performs comprehensive pre-flight
     *          safety checks tailored for submarine operation. Extends the base
     *          AP_Arming system with submarine-specific checks including:
     *          - Leak detector functionality verification
     *          - Depth sensor calibration and health
     *          - Thruster configuration validation
     *          - Buoyancy and trim parameter verification
     *          - Underwater-specific sensor checks
     * 
     * @note Prevents arming unless all submarine safety systems are verified
     * @warning Bypassing arming checks can result in vehicle loss or damage
     * 
     * @see AP_Arming_Sub for submarine-specific safety check implementations
     */
    AP_Arming_Sub arming;
    /** @} */

    /** @name Vertical Motion Control
     *  @brief Altitude and depth control variables for submarine operation
     *  @{
     */
    
    /**
     * @brief Current vertical velocity (climb rate)
     * 
     * @details Filtered vertical velocity in cm/s indicating rate of depth change.
     *          Positive values indicate upward motion (ascending/surfacing),
     *          negative values indicate downward motion (descending/diving).
     *          Used for depth rate control and vertical motion feedback.
     * 
     * @note Critical for submarine depth control and surface/bottom detection
     * @units cm/s (positive = ascending, negative = descending)
     */
    int16_t climb_rate;
    /** @} */

    /** @name Motion Tracking and Analysis
     *  @brief Vehicle motion state tracking for navigation analysis
     *  @{
     */
    
    /**
     * @brief Quarter-turn accumulator for rotation tracking
     * 
     * @details Tracks accumulated quarter-turn rotations (90-degree increments)
     *          for navigation analysis and pattern detection. Used to identify
     *          circular patterns and total rotation during missions.
     */
    int32_t quarter_turn_count;
    
    /**
     * @brief Previous turn state for motion analysis
     * 
     * @details Records the last detected turn state for comparison with current
     *          motion to identify changes in turning behavior and update the
     *          quarter turn counter accordingly.
     */
    uint8_t last_turn_state;
    /** @} */

    /** @name Input Processing and Control
     *  @brief Pilot input processing and control authority management
     *  @{
     */
    
    /**
     * @brief Input scaling gain factor
     * 
     * @details Dynamic gain factor applied to pilot inputs for variable control
     *          sensitivity. Allows for fine control adjustments based on mission
     *          requirements, environmental conditions, or pilot preference.
     */
    float gain;

    /**
     * @brief Input hold engagement status
     * 
     * @details Flag indicating whether input hold mode is currently active.
     *          When engaged, the system maintains the last known input values
     *          even if pilot input is lost, providing smoother operation during
     *          intermittent control signal issues.
     */
    bool input_hold_engaged;

    /**
     * @brief Roll/pitch vs forward/lateral control mode flag
     * 
     * @details Control mode flag determining input interpretation:
     *          - true: Inputs control roll and pitch attitudes directly
     *          - false: Inputs control forward/backward and lateral motion
     *          
     *          Allows switching between attitude-based and velocity-based
     *          control modes for different operational requirements.
     */
    bool roll_pitch_flag = false;
    /** @} */

    /** @name Position and Location Tracking
     *  @brief Current vehicle position and location management
     *  @{
     */
    
    /**
     * @brief Current submarine 3D location
     * 
     * @details Complete 3D position of the submarine including latitude,
     *          longitude, and altitude (depth) relative to the home position.
     *          Continuously updated by the navigation system and used for
     *          position control, waypoint navigation, and mission execution.
     * 
     * @note Altitude/depth is relative to the defined home position
     * @see Location class for coordinate system and reference frame details
     */
    Location current_loc;
    /** @} */

    /** @name Yaw Control and Heading Management
     *  @brief Comprehensive yaw control system for submarine heading management
     *  @{
     */
    
    /**
     * @brief Current automatic yaw control mode
     * 
     * @details Defines the active automatic yaw control behavior in autonomous
     *          flight modes. Determines how the submarine's heading is controlled
     *          during autonomous operations including ROI tracking, path following,
     *          and waypoint navigation.
     * 
     * @see AUTO_YAW_MODE enumeration for available yaw control modes
     */
    uint8_t auto_yaw_mode;
    
    /**
     * @brief Yaw rate-only control flag
     * 
     * @details When true, yaw control operates in rate-only mode where only
     *          yaw rate commands are processed rather than absolute heading
     *          targets. Useful for applications requiring smooth yaw rate
     *          control without heading hold functionality.
     */
    bool yaw_rate_only;

    /**
     * @brief Region of Interest (ROI) waypoint for yaw tracking
     * 
     * @details 3D position vector defining the location that the submarine should
     *          orient toward when auto_yaw_mode is set to AUTO_YAW_ROI. Enables
     *          the submarine to maintain visual or sensor contact with a specific
     *          target location during mission execution.
     * 
     * @note Used for camera pointing, sensor targeting, and inspection tasks
     */
    Vector3f roi_WP;

    /**
     * @brief Bearing to current yaw look-at waypoint
     * 
     * @details Calculated bearing (in degrees) from the submarine's current
     *          position to the target waypoint for yaw pointing. Updated
     *          continuously during ROI tracking and look-at operations.
     * 
     * @units degrees (0-360)
     */
    float yaw_look_at_WP_bearing;

    /**
     * @brief Cross-track error correction heading
     * 
     * @details Heading correction (in degrees) applied to compensate for
     *          cross-track error during path following. Helps maintain
     *          the submarine on the desired track between waypoints by
     *          adjusting heading to correct for lateral drift.
     * 
     * @units degrees
     */
    float yaw_xtrack_correct_heading;

    /**
     * @brief Target heading for look-at-heading mode
     * 
     * @details Desired heading (in centidegrees) when operating in
     *          YAW_LOOK_AT_HEADING mode. The submarine will rotate to
     *          and maintain this specific compass heading.
     * 
     * @units centidegrees (0-35999)
     */
    int32_t yaw_look_at_heading;

    /**
     * @brief Yaw slew rate for heading changes
     * 
     * @details Maximum yaw rate (in degrees per second) allowed during
     *          heading changes in look-at-heading mode. Prevents rapid
     *          heading changes that could destabilize the submarine or
     *          cause excessive motion.
     * 
     * @units degrees/second
     */
    int16_t yaw_look_at_heading_slew;

    /**
     * @brief Look-ahead bearing for path following
     * 
     * @details Computed bearing (in degrees) for look-ahead navigation
     *          where the submarine orients toward a point ahead on the
     *          planned path rather than the immediate next waypoint.
     *          Provides smoother path following and reduces oscillation.
     * 
     * @units degrees (0-360)
     */
    float yaw_look_ahead_bearing;
    /** @} */

    // Delay Mission Scripting Command
    int32_t condition_value;  // used in condition commands (eg delay, change alt, etc.)
    uint32_t condition_start;

    /** @name Navigation and Control Systems
     *  @brief Core navigation and control subsystems for submarine operation
     *  @{
     */
    
    /**
     * @brief Inertial navigation system for position estimation
     * 
     * @details Advanced inertial navigation system providing continuous position,
     *          velocity, and acceleration estimates by fusing IMU data with
     *          external position references. Critical for submarine navigation
     *          in GPS-denied underwater environments.
     *          
     *          Provides high-rate navigation updates essential for stable
     *          control and precise maneuvering in underwater conditions.
     * 
     * @note Primary navigation system for underwater GPS-denied operation
     */
    AP_InertialNav inertial_nav;

    /**
     * @brief AHRS (Attitude Heading Reference System) view interface
     * 
     * @details Specialized view interface to the AHRS system providing attitude
     *          and heading information from multiple sensor sources. Offers
     *          customizable coordinate frame transformations and filtered
     *          attitude data optimized for submarine control applications.
     */
    AP_AHRS_View ahrs_view;

    /**
     * @brief Submarine-specific attitude control system
     * 
     * @details Advanced attitude control system specifically designed for
     *          submarine operation with 6DOF control capabilities. Manages
     *          roll, pitch, and yaw control with underwater-specific tuning
     *          and compensation for buoyancy effects and thruster dynamics.
     *          
     *          Features include:
     *          - Buoyancy-compensated attitude control
     *          - 6DOF thruster mixing integration
     *          - Underwater-optimized PID parameters
     *          - Dynamic stability augmentation
     * 
     * @note Inherits from AC_AttitudeControl with submarine specializations
     */
    AC_AttitudeControl_Sub attitude_control;

    /**
     * @brief Position control system for submarine maneuvering
     * 
     * @details 3D position control system providing precise positioning
     *          capability in all three translational axes. Integrates with
     *          the attitude controller to achieve stable position hold and
     *          smooth trajectory following in underwater environments.
     *          
     *          Supports GPS-based and visual odometry positioning modes
     *          with automatic sensor switching and failover capabilities.
     */
    AC_PosControl pos_control;

    /**
     * @brief Waypoint navigation controller
     * 
     * @details Advanced waypoint navigation system for autonomous submarine
     *          missions. Provides smooth trajectory generation between waypoints
     *          with configurable speed profiles and path optimization for
     *          underwater vehicle dynamics.
     *          
     *          Features 3D waypoint navigation with depth-aware path planning
     *          and obstacle avoidance integration.
     */
    AC_WPNav wp_nav;
    
    /**
     * @brief Loiter pattern navigation controller
     * 
     * @details Provides precise loiter (station-keeping) capability at a
     *          specific 3D position. Essential for inspection tasks, payload
     *          operations, and maintaining position in underwater currents.
     *          
     *          Includes drift compensation and current estimation for
     *          improved station-keeping performance.
     */
    AC_Loiter loiter_nav;
    
    /**
     * @brief Circular navigation pattern controller
     * 
     * @details Implements circular flight patterns around a specified center
     *          point with configurable radius and speed. Useful for inspection
     *          tasks, surveillance patterns, and systematic area coverage.
     *          
     *          Supports both horizontal and helical (3D) circular patterns
     *          optimized for underwater vehicle capabilities.
     */
    AC_Circle circle_nav;
    /** @} */

    /** @name Camera and Imaging Systems
     *  @brief Camera control and mount stabilization for underwater imaging
     *  @{
     */
    
#if AP_CAMERA_ENABLED
    /**
     * @brief Camera control system for underwater photography and video
     * 
     * @details Comprehensive camera control system configured with logging
     *          capabilities for underwater imaging applications. Supports
     *          trigger control, image capture sequencing, and integration
     *          with mission planning for automated photography surveys.
     *          
     *          Essential for underwater inspection, mapping, and scientific
     *          data collection missions requiring precise image capture timing.
     * 
     * @note Configured with MASK_LOG_CAMERA for detailed operation logging
     */
    AP_Camera camera{MASK_LOG_CAMERA};
#endif

#if HAL_MOUNT_ENABLED
    /**
     * @brief Camera/antenna mount control and stabilization system
     * 
     * @details Advanced gimbal control system providing camera stabilization
     *          and pointing capability for underwater applications. Compensates
     *          for submarine motion to maintain stable imaging and enables
     *          precise camera pointing for inspection and surveying tasks.
     *          
     *          Supports multiple mount types and provides both manual control
     *          and automatic tracking modes for ROI (Region of Interest) imaging.
     */
    AP_Mount camera_mount;
#endif
    /** @} */

    /** @name Advanced Navigation and Safety Systems
     *  @brief Additional navigation aids and safety systems
     *  @{
     */

#if AVOIDANCE_ENABLED
    /**
     * @brief Obstacle avoidance system for collision prevention
     * 
     * @details Advanced obstacle detection and avoidance system using
     *          proximity sensors, sonar, and other ranging devices to
     *          prevent collisions during autonomous operation. Critical
     *          for safe submarine operation in complex underwater environments.
     *          
     *          Integrates with navigation systems to provide automatic
     *          path deviation and safety margins during mission execution.
     */
    AC_Avoid avoid;
#endif

#if HAL_RALLY_ENABLED
    /**
     * @brief Rally point system for emergency navigation
     * 
     * @details Emergency navigation system providing predefined safe locations
     *          (rally points) that the submarine can navigate to during
     *          failsafe conditions or emergency situations. Particularly
     *          important for submarines operating in challenging underwater
     *          environments where surface recovery may be limited.
     */
    AP_Rally rally;
#endif

#if AP_TERRAIN_AVAILABLE
    /**
     * @brief Terrain data system for bottom-following navigation
     * 
     * @details Terrain database and processing system providing sea floor
     *          elevation data for advanced underwater navigation. Enables
     *          terrain-following flight modes and provides collision avoidance
     *          with the sea bottom during low-altitude operations.
     *          
     *          Critical for survey missions requiring consistent altitude
     *          above the sea floor regardless of depth variations.
     */
    AP_Terrain terrain;
#endif
    /** @} */

    /** @name GPS-Independent Control Systems  
     *  @brief Control systems for operation without GPS positioning
     *  @{
     */
    
    /**
     * @brief Structure for attitude control without GPS positioning system
     * 
     * @details Data structure supporting attitude and depth control operations
     *          when GPS positioning is unavailable. Essential for submarine
     *          operation where GPS is not available underwater and alternative
     *          positioning methods (visual odometry, acoustic positioning) may
     *          be intermittent.
     * 
     * @note Enables basic attitude control and depth management without
     *       absolute position references
     */
    struct attitude_no_gps_struct {
        uint32_t last_message_ms;           ///< Timestamp of last attitude control message
        mavlink_set_attitude_target_t packet; ///< MAVLink attitude target message data
    };

    /**
     * @brief GPS-independent attitude control state
     * 
     * @details State tracking for attitude control operations without GPS
     *          positioning. Maintains the most recent attitude target
     *          commands and timing information for GPS-denied operation modes.
     * 
     * @note Initialized to zero state for safe startup behavior
     */
    attitude_no_gps_struct set_attitude_target_no_gps {0};
    /** @} */

    /** @name Parameter System and State Tracking
     *  @brief Parameter management and operational state tracking
     *  @{
     */
    
    /**
     * @brief Parameter loading and management system
     * 
     * @details Core parameter system providing loading, validation, and
     *          management of all configurable submarine parameters. Handles
     *          parameter storage in EEPROM, default value assignment, and
     *          runtime parameter access throughout the system.
     * 
     * @note Critical for system configuration and persistent settings
     */
    AP_Param param_loader;

    /**
     * @brief Last recorded pilot heading command
     * 
     * @details Stores the most recent pilot heading input for reference
     *          and timeout detection. Used to track pilot control activity
     *          and implement control authority management between manual
     *          and autonomous modes.
     * 
     * @units centidegrees (0-35999)
     */
    uint32_t last_pilot_heading;
    
    /**
     * @brief Timestamp of last pilot yaw input
     * 
     * @details Records when the pilot last provided yaw control input.
     *          Used for pilot input timeout detection and smooth
     *          transitions between manual and automatic yaw control modes.
     * 
     * @units milliseconds (system timestamp)
     */
    uint32_t last_pilot_yaw_input_ms;
    
    /**
     * @brief Terrain failsafe recovery start time
     * 
     * @details Timestamp marking the beginning of terrain data recovery
     *          attempts during terrain failsafe conditions. Used to track
     *          recovery duration and implement timeout logic for terrain
     *          failsafe recovery procedures.
     * 
     * @units milliseconds (system timestamp)
     */
    uint32_t fs_terrain_recover_start_ms;
    /** @} */

    /** @name Static Configuration Tables
     *  @brief Static data structures defining system configuration
     *  @{
     */
    
    /**
     * @brief Scheduler task configuration table
     * 
     * @details Static array defining all scheduled tasks, their execution
     *          frequencies, and priorities for the submarine autopilot.
     *          Configures the real-time task scheduler with submarine-specific
     *          timing requirements and task dependencies.
     */
    static const AP_Scheduler::Task scheduler_tasks[];
    
    /**
     * @brief Parameter information table
     * 
     * @details Static table containing metadata for all configurable parameters
     *          including data types, storage locations, default values, and
     *          validation ranges. Used by the parameter system for automatic
     *          parameter management and ground station integration.
     */
    static const AP_Param::Info var_info[];
    
    /**
     * @brief Data logging structure definitions
     * 
     * @details Static array defining the structure and format of all logged
     *          data messages. Provides message layouts for binary log files
     *          and enables post-flight analysis tools to properly decode
     *          submarine flight data.
     */
    static const struct LogStructure log_structure[];
    /** @} */

    /** @name Real-Time Control Loop Methods
     *  @brief Core control loop functions executing at various frequencies
     *  @{
     */
    
    /**
     * @brief Execute rate controller for high-frequency attitude control
     * 
     * @details High-frequency control loop managing attitude stabilization
     *          and rate control for the submarine. Typically executes at
     *          400Hz or higher to maintain stable attitude control and
     *          precise thruster command generation.
     *          
     *          Processes gyroscope data, computes attitude errors, and
     *          generates motor commands for 6DOF submarine control.
     * 
     * @note Critical timing function - must complete within allocated time slice
     * @warning Delays in this function can cause attitude control instability
     */
    void run_rate_controller();
    
    /**
     * @brief Medium frequency control loop (50Hz)
     * 
     * @details Control loop executing at 50Hz handling medium-priority tasks
     *          including navigation updates, position control, mode processing,
     *          and sensor fusion. Balances computational load while maintaining
     *          responsive submarine control.
     * 
     * @note Executes at 50Hz rate for balance of performance and efficiency
     */
    void fifty_hz_loop();
    
    /**
     * @brief Update battery monitoring and compass systems
     * 
     * @details Updates battery voltage/current monitoring and compass heading
     *          calculations. Critical for submarine safety monitoring and
     *          navigation accuracy, particularly important for underwater
     *          operation where battery management is crucial.
     * 
     * @note Battery monitoring is critical for submarine safety
     */
    void update_batt_compass(void);
    
    /**
     * @brief Low frequency logging operations (10Hz)
     * 
     * @details Handles data logging operations at 10Hz rate including
     *          system status, sensor health, and performance metrics.
     *          Provides comprehensive flight data recording while
     *          minimizing computational overhead.
     */
    void ten_hz_logging_loop();
    
    /**
     * @brief Medium frequency logging operations (25Hz)
     * 
     * @details Logging operations executing at 25Hz for higher resolution
     *          data capture of critical flight parameters. Captures navigation
     *          data, control outputs, and sensor readings at sufficient
     *          rate for detailed post-flight analysis.
     */
    void twentyfive_hz_logging();
    
    /**
     * @brief High frequency logging for control analysis
     * 
     * @details High-rate logging of control loop data for performance
     *          analysis and system tuning. Captures detailed control
     *          system behavior for engineering analysis and troubleshooting.
     */
    void loop_rate_logging();
    
    /**
     * @brief Low frequency maintenance tasks (3Hz)
     * 
     * @details Executes maintenance and housekeeping tasks at 3Hz including
     *          parameter updates, system health checks, and non-critical
     *          system monitoring. Provides regular system maintenance
     *          without impacting high-frequency control performance.
     */
    void three_hz_loop();
    
    /**
     * @brief Very low frequency system tasks (1Hz)
     * 
     * @details Handles very low frequency tasks including statistics
     *          reporting, long-term health monitoring, and periodic
     *          system maintenance. Executed once per second to minimize
     *          computational overhead.
     */
    void one_hz_loop();
    /** @} */
    /** @name Navigation and Motion Tracking
     *  @brief Navigation state tracking and motion analysis methods
     *  @{
     */
    
    /**
     * @brief Update turn counter for navigation analysis
     * 
     * @details Analyzes current vehicle motion to detect and count turning
     *          behavior. Updates the quarter turn counter for navigation
     *          pattern analysis and mission progress tracking.
     * 
     * @note Used for pattern recognition and navigation analysis
     */
    void update_turn_counter();
    
    /**
     * @brief Read and process AHRS attitude data
     * 
     * @details Reads attitude and heading reference system data including
     *          roll, pitch, yaw angles and angular rates. Updates internal
     *          attitude state used throughout the submarine control system.
     * 
     * @note Critical for attitude control and navigation accuracy
     */
    void read_AHRS(void);
    
    /**
     * @brief Update altitude/depth estimation and control
     * 
     * @details Updates submarine depth/altitude estimates using barometric
     *          pressure sensors, rangefinders, and inertial navigation.
     *          Critical for depth control and underwater navigation.
     * 
     * @note Essential for submarine depth management and surface/bottom detection
     */
    void update_altitude();
    /** @} */

    /** @name Pilot Input Processing
     *  @brief Methods for processing and interpreting pilot control inputs
     *  @{
     */
    
    /**
     * @brief Calculate input smoothing gain factor
     * 
     * @details Computes dynamic gain factor for pilot input smoothing based
     *          on current flight conditions and configuration parameters.
     *          Provides variable control sensitivity for different operational
     *          requirements.
     * 
     * @return float Smoothing gain factor for input processing
     * 
     * @note Allows adaptive control sensitivity based on conditions
     */
    float get_smoothing_gain();
    
    /**
     * @brief Convert pilot inputs to desired lean angles
     * 
     * @details Converts raw pilot roll and pitch inputs to desired lean angles
     *          with proper scaling and limit enforcement. Accounts for control
     *          mode, input gains, and configured angle limits for safe operation.
     * 
     * @param[in]  roll_in    Raw pilot roll input
     * @param[in]  pitch_in   Raw pilot pitch input  
     * @param[out] roll_out   Desired roll angle output (degrees)
     * @param[out] pitch_out  Desired pitch angle output (degrees)
     * @param[in]  angle_max  Maximum allowed lean angle (degrees)
     * 
     * @note Critical for translating pilot intent to safe vehicle commands
     */
    void get_pilot_desired_lean_angles(float roll_in, float pitch_in, float &roll_out, float &pitch_out, float angle_max);
    
    /**
     * @brief Calculate desired yaw rate from pilot input
     * 
     * @details Converts pilot yaw stick position to desired yaw rate with
     *          appropriate scaling, expo curves, and rate limiting for
     *          smooth and predictable yaw control response.
     * 
     * @param[in] stick_angle Pilot yaw stick position
     * @return float Desired yaw rate in degrees per second
     * 
     * @note Provides smooth yaw response with configurable expo and limits
     */
    float get_pilot_desired_yaw_rate(int16_t stick_angle) const;
    
    /**
     * @brief Calculate desired climb rate from throttle input
     * 
     * @details Converts pilot throttle input to desired vertical velocity
     *          (climb/descent rate) for submarine depth control. Includes
     *          deadband processing and rate limiting for stable depth control.
     * 
     * @param[in] throttle_control Pilot throttle input value
     * @return float Desired climb rate in cm/s (positive = ascending)
     * 
     * @note Critical for submarine depth control and safe ascent/descent rates
     */
    float get_pilot_desired_climb_rate(float throttle_control);
    
    /**
     * @brief Calculate desired horizontal rate from channel input
     * 
     * @details Converts pilot channel input (forward/lateral) to desired
     *          horizontal velocity for submarine translation control.
     *          Provides smooth velocity control for precise positioning.
     * 
     * @param[in] channel RC channel providing horizontal input
     * @return float Desired horizontal rate in cm/s
     * 
     * @note Used for forward/backward and lateral submarine motion control
     */
    float get_pilot_desired_horizontal_rate(RC_Channel *channel) const;
    /** @} */

    /** @name Navigation and Attitude Calculation
     *  @brief Navigation calculation and coordinate transformation methods
     *  @{
     */
    
    /**
     * @brief Check for EKF yaw reset events
     * 
     * @details Monitors the Extended Kalman Filter for yaw reset events
     *          that can occur due to compass failures or magnetic interference.
     *          Updates reset timestamps and triggers appropriate responses
     *          to maintain navigation accuracy.
     * 
     * @note Critical for detecting and handling compass-related navigation issues
     */
    void check_ekf_yaw_reset();
    
    /**
     * @brief Calculate yaw angle for Region of Interest pointing
     * 
     * @details Computes the required yaw angle to point the submarine toward
     *          a specified Region of Interest (ROI) location. Used for camera
     *          pointing, sensor targeting, and automated tracking applications.
     * 
     * @return float Required yaw angle in degrees to point toward ROI
     * 
     * @note Essential for inspection tasks and automated target tracking
     */
    float get_roi_yaw();
    
    /**
     * @brief Calculate look-ahead yaw for path following
     * 
     * @details Computes optimal yaw angle for look-ahead path following
     *          navigation. Points the submarine toward a calculated point
     *          ahead on the flight path rather than directly at the next
     *          waypoint for smoother trajectory following.
     * 
     * @return float Look-ahead yaw angle in degrees
     * 
     * @note Improves path following smoothness and reduces oscillation
     */
    float get_look_ahead_yaw();
    
    /**
     * @brief Rotate coordinates from body frame to North-East frame
     * 
     * @details Transforms coordinate values from the submarine's body-fixed
     *          reference frame to the North-East navigation frame using
     *          current heading information. Essential for translating
     *          body-relative commands to earth-relative navigation.
     * 
     * @param[in,out] x X-axis coordinate (forward/back in body, North/South in NE)
     * @param[in,out] y Y-axis coordinate (left/right in body, East/West in NE)
     * 
     * @note Critical for coordinate frame transformations in navigation
     */
    void rotate_body_frame_to_NE(float &x, float &y);
    /** @} */
#if HAL_LOGGING_ENABLED
    // methods for AP_Vehicle:
    const AP_Int32 &get_log_bitmask() override { return g.log_bitmask; }
    const struct LogStructure *get_log_structures() const override {
        return log_structure;
    }
    uint8_t get_num_log_structures() const override;

    void Log_Write_Control_Tuning();
    void Log_Write_Attitude();
    void Log_Write_Data(LogDataID id, int32_t value);
    void Log_Write_Data(LogDataID id, uint32_t value);
    void Log_Write_Data(LogDataID id, int16_t value);
    void Log_Write_Data(LogDataID id, uint16_t value);
    void Log_Write_Data(LogDataID id, float value);
    void Log_Write_GuidedTarget(uint8_t target_type, const Vector3f& pos_target, const Vector3f& vel_target);
    void Log_Write_Vehicle_Startup_Messages();
#endif
    void load_parameters(void) override;
    void userhook_init();
    void userhook_FastLoop();
    void userhook_50Hz();
    void userhook_MediumLoop();
    void userhook_SlowLoop();
    void userhook_SuperSlowLoop();
    void update_home_from_EKF();
    void set_home_to_current_location_inflight();
    bool set_home_to_current_location(bool lock) override WARN_IF_UNUSED;
    bool set_home(const Location& loc, bool lock) override WARN_IF_UNUSED;
    float get_alt_rel() const WARN_IF_UNUSED;
    float get_alt_msl() const WARN_IF_UNUSED;
    void exit_mission();
    void set_origin(const Location& loc);
    bool ensure_ekf_origin();
    bool verify_loiter_unlimited();
    bool verify_loiter_time();
    bool verify_wait_delay();
    bool verify_within_distance();
    bool verify_yaw();

    /** @name Failsafe Safety System Methods
     *  @brief Critical safety monitoring and failsafe response methods
     *  @{
     */
    
    /**
     * @brief Monitor critical sensor health for failsafe conditions
     * 
     * @details Continuously monitors health and status of critical sensors
     *          including depth sensors, IMU, compass, and other safety-critical
     *          instruments. Triggers appropriate failsafe responses when sensor
     *          failures are detected that could compromise safe operation.
     * 
     * @note Called regularly to ensure sensor-based safety monitoring
     * @warning Sensor failures can trigger immediate failsafe actions
     */
    void failsafe_sensors_check(void);
    
    /**
     * @brief Check for crash/collision detection
     * 
     * @details Monitors accelerometer and other sensors for impact or collision
     *          signatures that indicate the submarine has crashed or collided
     *          with an obstacle. Triggers safety responses to prevent further
     *          damage and enable recovery procedures.
     * 
     * @note Critical for underwater collision detection and damage prevention
     */
    void failsafe_crash_check();
    
    /**
     * @brief Monitor Extended Kalman Filter health for navigation failsafe
     * 
     * @details Checks EKF health metrics including innovation consistency,
     *          position/velocity covariances, and filter stability. Triggers
     *          navigation failsafe when the primary navigation system becomes
     *          unreliable, potentially switching to backup navigation modes.
     * 
     * @note Primary navigation system health monitoring
     * @warning EKF failure can cause loss of position control
     */
    void failsafe_ekf_check(void);
    
    /**
     * @brief Handle battery failsafe conditions and responses
     * 
     * @details Processes battery failsafe events including low voltage and
     *          capacity warnings. Executes appropriate response actions based
     *          on failsafe configuration and current battery state. Critical
     *          for preventing power-related vehicle loss.
     * 
     * @param[in] type_str String description of battery failsafe type
     * @param[in] action   Failsafe action code to execute
     * 
     * @note Battery management is critical for submarine safety
     * @warning Battery failsafe can trigger emergency surface procedures
     */
    void handle_battery_failsafe(const char* type_str, const int8_t action);
    
    /**
     * @brief Monitor ground control station communication for failsafe
     * 
     * @details Checks GCS communication link health including heartbeat
     *          messages, command acknowledgments, and link quality metrics.
     *          Triggers communication failsafe when GCS contact is lost,
     *          potentially switching to autonomous or emergency modes.
     * 
     * @note Monitors critical ground control communication link
     */
    void failsafe_gcs_check();
    
    /**
     * @brief Monitor pilot input for control authority failsafe
     * 
     * @details Checks pilot control input health including RC signal quality,
     *          manual control messages, and joystick connectivity. Triggers
     *          pilot input failsafe when manual control capability is lost,
     *          ensuring safe autonomous operation or controlled emergency response.
     * 
     * @note Critical for maintaining control authority and pilot override
     */
    void failsafe_pilot_input_check(void);
    
    /**
     * @brief Set all control outputs to safe neutral positions
     * 
     * @details Commands all motors and control surfaces to neutral/safe
     *          positions to prevent unwanted vehicle motion during failsafe
     *          conditions or system transitions. Critical for safe failsafe
     *          behavior and preventing loss of control.
     * 
     * @note Used during failsafe entry and emergency conditions
     * @warning Essential for preventing uncontrolled vehicle motion
     */
    void set_neutral_controls(void);
    
    /**
     * @brief Check terrain data availability for navigation failsafe
     * 
     * @details Monitors terrain database availability and quality for
     *          terrain-following operations. Triggers terrain failsafe when
     *          sea floor data becomes unavailable, potentially affecting
     *          bottom-following flight modes and collision avoidance.
     * 
     * @note Important for terrain-aware navigation modes
     */
    void failsafe_terrain_check();
    
    /**
     * @brief Update terrain data availability status
     * 
     * @details Updates internal terrain system status based on data availability
     *          and quality assessments. Used to maintain terrain failsafe state
     *          and enable recovery when terrain data becomes available again.
     * 
     * @param[in] data_ok True if terrain data is available and reliable
     * 
     * @note Maintains terrain system health status for failsafe decisions
     */
    void failsafe_terrain_set_status(bool data_ok);
    
    /**
     * @brief Handle terrain failsafe event occurrence
     * 
     * @details Executes terrain failsafe response when terrain data becomes
     *          unavailable during terrain-dependent operations. May trigger
     *          altitude changes, mode transitions, or emergency procedures
     *          to ensure safe operation without terrain reference data.
     * 
     * @note Triggered when terrain data loss threatens safe operation
     */
    void failsafe_terrain_on_event();
    
    /**
     * @brief Enable main loop failsafe monitoring
     * 
     * @details Activates comprehensive failsafe monitoring within the main
     *          control loop. Enables all configured failsafe checks and
     *          response systems for normal operational safety monitoring.
     * 
     * @note Enables active safety monitoring during normal operation
     */
    void mainloop_failsafe_enable();
    
    /**
     * @brief Disable main loop failsafe monitoring
     * 
     * @details Temporarily disables failsafe monitoring, typically used
     *          during specific operational phases like initialization or
     *          testing where normal failsafe responses may be inappropriate.
     * 
     * @warning Use with extreme caution - disables critical safety systems
     * @note Should only be used during specific initialization procedures
     */
    void mainloop_failsafe_disable();
    /** @} */
#if AP_FENCE_ENABLED
    void fence_check();
    void fence_checks_async() override;
#endif
    /** @name Flight Mode Management
     *  @brief Methods for controlling and managing submarine flight modes
     *  @{
     */
    
    /**
     * @brief Set submarine flight mode with specified reason
     * 
     * @details Attempts to change the submarine's flight mode to the specified
     *          mode with proper validation and safety checks. Performs mode
     *          transition validation and executes entry/exit procedures for
     *          safe mode transitions.
     * 
     * @param[in] mode   Target flight mode to activate
     * @param[in] reason Reason for mode change (pilot, failsafe, mission, etc.)
     * @return true if mode change successful, false if rejected
     * 
     * @note All mode changes must pass safety validation
     * @warning Invalid mode transitions may be rejected for safety
     */
    bool set_mode(Mode::Number mode, ModeReason reason);
    
    /**
     * @brief Set flight mode using numeric mode identifier (override)
     * 
     * @details Overrides base vehicle method to provide submarine-specific
     *          mode setting with numeric mode values. Provides compatibility
     *          with external systems using numeric mode representations.
     * 
     * @param[in] new_mode Numeric flight mode identifier
     * @param[in] reason   Reason for mode change
     * @return true if mode change successful, false if rejected
     * 
     * @note Overrides AP_Vehicle base implementation for submarine specifics
     */
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override;
    
    /**
     * @brief Get current active flight mode (override)
     * 
     * @details Returns the currently active flight mode as a numeric value.
     *          Overrides the base vehicle implementation to provide submarine-
     *          specific mode reporting for external systems and telemetry.
     * 
     * @return uint8_t Current flight mode as numeric identifier
     * 
     * @note Provides current mode for external system integration
     */
    uint8_t get_mode() const override { return (uint8_t)control_mode; }
    
    /**
     * @brief Update flight mode processing and control
     * 
     * @details Executes the active flight mode's update cycle including
     *          control processing, navigation updates, and mode-specific
     *          behaviors. Called regularly to maintain active flight mode
     *          operation and implement mode-specific control algorithms.
     * 
     * @note Called every control cycle to maintain active mode operation
     */
    void update_flight_mode();
    
    /**
     * @brief Execute flight mode exit and entry procedures
     * 
     * @details Handles clean exit from the old flight mode and proper
     *          initialization of the new flight mode. Ensures proper
     *          state transitions and resource management during mode
     *          changes to prevent control discontinuities.
     * 
     * @param[in] old_control_mode Previous flight mode being exited
     * @param[in] new_control_mode New flight mode being entered
     * 
     * @note Critical for smooth mode transitions and state management
     */
    void exit_mode(Mode::Number old_control_mode, Mode::Number new_control_mode);
    
    /**
     * @brief Notify external systems of flight mode changes
     * 
     * @details Sends flight mode change notifications to ground control
     *          stations, logging systems, and other external interfaces.
     *          Ensures all monitoring systems are aware of current
     *          operational mode for proper status tracking.
     * 
     * @note Provides mode status to external monitoring systems
     */
    void notify_flight_mode();
    /** @} */
    /** @name Submarine-Specific Operations
     *  @brief Methods for submarine-specific sensing and control operations
     *  @{
     */
    
    /**
     * @brief Read and process inertial sensor data
     * 
     * @details Reads accelerometer and gyroscope data from inertial measurement
     *          units and processes the raw sensor data for attitude estimation
     *          and motion detection. Critical for submarine attitude control
     *          and navigation in GPS-denied underwater environments.
     * 
     * @note Essential for attitude determination and motion sensing
     */
    void read_inertia();
    
    /**
     * @brief Update surface and bottom detection systems
     * 
     * @details Processes sensor data to detect when the submarine is at the
     *          water surface or in contact with the sea bottom. Uses pressure
     *          sensors, rangefinders, and other sensors to determine proximity
     *          to boundaries and update surface/bottom status flags.
     *          
     *          Critical for:
     *          - Surface mode operation and GPS acquisition
     *          - Bottom landing detection and safety
     *          - Depth control system boundaries
     *          - Emergency surface procedures
     * 
     * @note Submarine-specific functionality not present in other vehicle types
     * @warning Accurate detection is critical for safe submarine operation
     */
    void update_surface_and_bottom_detector();
    
    /**
     * @brief Set submarine surface detection status
     * 
     * @details Updates internal status flags and systems when the submarine
     *          reaches or leaves the water surface. Triggers appropriate
     *          responses including GPS acquisition, communication mode changes,
     *          and navigation system updates.
     * 
     * @param[in] at_surface True if submarine is at water surface, false otherwise
     * 
     * @note Critical for surface operations and GPS navigation modes
     */
    void set_surfaced(bool at_surface);
    
    /**
     * @brief Set submarine bottom contact detection status
     * 
     * @details Updates internal status flags when the submarine contacts
     *          or leaves the sea bottom. Triggers appropriate responses
     *          for bottom landing operations, sea floor following modes,
     *          and safety procedures.
     * 
     * @param[in] at_bottom True if submarine is at sea bottom, false otherwise
     * 
     * @note Important for bottom landing operations and sea floor navigation
     */
    void set_bottomed(bool at_bottom);
    
    /**
     * @brief Generate and output motor commands to thrusters
     * 
     * @details Processes control system outputs through the 6DOF motor mixer
     *          and generates appropriate thruster commands. Handles thruster
     *          mixing, individual motor limits, and outputs final motor
     *          commands to ESCs and thruster controllers.
     *          
     *          Includes safety checks and failsafe overrides to ensure
     *          safe thruster operation in all conditions.
     * 
     * @note Critical for submarine propulsion and maneuvering control
     * @warning Motor output directly affects submarine motion and safety
     */
    void motors_output();
    /** @} */
    void init_rc_in();
    void init_rc_out();
#if AP_SUB_RC_ENABLED
    void rc_loop(); 
    void read_radio();  
        // last valid RC input time
    uint32_t last_radio_update_ms;
    void set_failsafe_radio(bool b);
    void set_throttle_and_failsafe(uint16_t throttle_pwm);
    void failsafe_radio_off_event();
    void failsafe_radio_on_event();
#endif
    void enable_motor_output();
    void init_joystick();
    void transform_manual_control_to_rc_override(int16_t x, int16_t y, int16_t z, int16_t r, uint16_t buttons, uint16_t buttons2, uint8_t enabled_extensions,
            int16_t s,
            int16_t t,
            int16_t aux1,
            int16_t aux2,
            int16_t aux3,
            int16_t aux4,
            int16_t aux5,
            int16_t aux6);
    void handle_jsbutton_press(uint8_t button,bool shift=false,bool held=false);
    void handle_jsbutton_release(uint8_t button, bool shift);
    JSButton* get_button(uint8_t index);
    void default_js_buttons(void);
    void clear_input_hold();
    void read_barometer(void);
    void init_rangefinder(void);
    void read_rangefinder(void);
    void terrain_update();
    void terrain_logging();
    /** @name System Initialization and Configuration
     *  @brief Core system startup and configuration methods
     *  @{
     */
    
    /**
     * @brief Initialize ArduPilot submarine autopilot system
     * 
     * @details Primary system initialization method that sets up all submarine
     *          subsystems including sensors, motors, navigation, communication,
     *          and safety systems. Overrides the base AP_Vehicle initialization
     *          with submarine-specific setup procedures.
     *          
     *          Initialization sequence includes:
     *          - Hardware abstraction layer setup
     *          - Sensor calibration and validation  
     *          - Motor and thruster configuration
     *          - Navigation system initialization
     *          - Safety system activation
     *          - Parameter loading and validation
     * 
     * @note This is the main entry point for submarine system initialization
     * @warning Initialization failure can prevent vehicle operation
     */
    void init_ardupilot() override;
    
    /**
     * @brief Get scheduler task configuration for this vehicle type
     * 
     * @details Provides the scheduler with submarine-specific task configuration
     *          including task list, count, and logging requirements. Overrides
     *          the base vehicle implementation to provide submarine-optimized
     *          task scheduling parameters.
     * 
     * @param[out] tasks     Reference to task array pointer  
     * @param[out] task_count Number of configured tasks
     * @param[out] log_bit   Logging mask for scheduler tasks
     * 
     * @note Critical for proper real-time task scheduling setup
     */
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                             uint8_t &task_count,
                             uint32_t &log_bit) override;
    
    /**
     * @brief Initialize inertial navigation system on ground/surface
     * 
     * @details Performs INS initialization and gyro calibration while the
     *          submarine is stationary at the surface. Critical for establishing
     *          accurate attitude and navigation references before diving.
     * 
     * @note Must be performed while submarine is stationary at surface
     * @warning Moving during INS initialization can cause navigation errors
     */
    void startup_INS_ground();
    /** @} */

    /** @name Position and Navigation Status Checks
     *  @brief Methods for validating navigation system health and capability
     *  @{
     */
    
    /**
     * @brief Check if position estimation is reliable for navigation
     * 
     * @details Comprehensive check of position estimation accuracy and health
     *          across all available position sources including GPS, visual
     *          odometry, and inertial navigation. Returns true only when
     *          position data is suitable for autonomous navigation.
     * 
     * @return true if position estimation is reliable, false otherwise
     * 
     * @note Critical for enabling autonomous navigation modes
     * @warning False return prevents position-dependent flight modes
     */
    bool position_ok();
    
    /**
     * @brief Check Extended Kalman Filter position health
     * 
     * @details Validates EKF position estimates including accuracy metrics,
     *          covariance bounds, and innovation consistency. Ensures the
     *          primary navigation filter is providing reliable position data.
     * 
     * @return true if EKF position data is healthy, false otherwise
     * 
     * @note Primary navigation filter health check
     */
    bool ekf_position_ok();
    
    /**
     * @brief Check optical flow position estimation health
     * 
     * @details Validates optical flow sensor data quality and position
     *          estimation accuracy for visual odometry navigation. Important
     *          for GPS-denied submarine navigation using visual references.
     * 
     * @return true if optical flow position data is reliable, false otherwise
     * 
     * @note Critical for visual navigation in GPS-denied environments
     */
    bool optflow_position_ok();
    
    /**
     * @brief Determine if specified data should be logged
     * 
     * @details Checks logging configuration and system state to determine
     *          if data matching the specified mask should be logged. Helps
     *          manage logging overhead while ensuring critical data capture.
     * 
     * @param[in] mask Logging mask bits to check
     * @return true if logging is enabled for specified mask, false otherwise
     * 
     * @note Used throughout system to control selective data logging
     */
    bool should_log(uint32_t mask);
    /** @} */
    bool start_command(const AP_Mission::Mission_Command& cmd);
    bool verify_command(const AP_Mission::Mission_Command& cmd);
    bool verify_command_callback(const AP_Mission::Mission_Command& cmd);

    bool do_guided(const AP_Mission::Mission_Command& cmd);
    void do_nav_wp(const AP_Mission::Mission_Command& cmd);
    void do_surface(const AP_Mission::Mission_Command& cmd);
    void do_RTL(void);
    void do_loiter_unlimited(const AP_Mission::Mission_Command& cmd);
    void do_circle(const AP_Mission::Mission_Command& cmd);
    void do_loiter_time(const AP_Mission::Mission_Command& cmd);
#if NAV_GUIDED
    void do_nav_guided_enable(const AP_Mission::Mission_Command& cmd);
    void do_guided_limits(const AP_Mission::Mission_Command& cmd);
#endif
    void do_nav_delay(const AP_Mission::Mission_Command& cmd);
    void do_wait_delay(const AP_Mission::Mission_Command& cmd);
    void do_within_distance(const AP_Mission::Mission_Command& cmd);
    void do_yaw(const AP_Mission::Mission_Command& cmd);
    void do_change_speed(const AP_Mission::Mission_Command& cmd);
    void do_set_home(const AP_Mission::Mission_Command& cmd);
    void do_roi(const AP_Mission::Mission_Command& cmd);
    void do_mount_control(const AP_Mission::Mission_Command& cmd);

    bool verify_nav_wp(const AP_Mission::Mission_Command& cmd);
    bool verify_surface(const AP_Mission::Mission_Command& cmd);
    bool verify_RTL(void);
    bool verify_circle(const AP_Mission::Mission_Command& cmd);
#if NAV_GUIDED
    bool verify_nav_guided_enable(const AP_Mission::Mission_Command& cmd);
#endif
    bool verify_nav_delay(const AP_Mission::Mission_Command& cmd);

    /** @name Submarine-Specific Failsafe Methods
     *  @brief Critical safety monitoring for underwater vehicle operation
     *  @{
     */
    
    /**
     * @brief Monitor for water leak detection failsafe
     * 
     * @details Checks leak detection sensors for water ingress into the
     *          submarine hull. Triggers immediate failsafe responses when
     *          leaks are detected to prevent vehicle loss and equipment
     *          damage. Critical safety system unique to underwater vehicles.
     *          
     *          Response actions may include:
     *          - Immediate emergency surface ascent
     *          - Warning notifications to pilot/GCS  
     *          - Motor shutdown or power reduction
     *          - Emergency ballast/buoyancy control
     * 
     * @note Critical submarine-specific safety system
     * @warning Leak detection can trigger immediate emergency responses
     */
    void failsafe_leak_check();
    
    /**
     * @brief Monitor internal pressure for hull integrity failsafe
     * 
     * @details Monitors internal pressure sensors to detect hull pressurization
     *          issues that could indicate seal failures or other pressure-related
     *          problems. Triggers appropriate responses to prevent structural damage
     *          and maintain safe operating conditions.
     *          
     *          Monitors for both over-pressure and under-pressure conditions
     *          that could indicate compromised hull integrity or ventilation issues.
     * 
     * @note Important for submarine structural integrity monitoring
     * @warning Pressure anomalies can indicate serious hull integrity issues
     */
    void failsafe_internal_pressure_check();
    
    /**
     * @brief Monitor internal temperature for thermal management failsafe
     * 
     * @details Checks internal temperature sensors for overheating conditions
     *          that could damage electronics or indicate cooling system failures.
     *          Critical for maintaining equipment reliability in sealed submarine
     *          environments where heat dissipation can be challenging.
     *          
     *          Triggers cooling system responses or operational limitations
     *          when temperature thresholds are exceeded.
     * 
     * @note Critical for electronics protection in sealed environments
     * @warning Overheating can cause equipment failure and mission loss
     */
    void failsafe_internal_temperature_check();

    /**
     * @brief Execute terrain failsafe response actions
     * 
     * @details Implements terrain failsafe response when terrain data becomes
     *          unavailable during terrain-dependent operations. Executes safe
     *          operational changes including altitude adjustments, mode changes,
     *          or emergency procedures to ensure continued safe operation.
     * 
     * @note Handles loss of terrain reference data during operations
     */
    void failsafe_terrain_act(void);
    /** @} */


    void translate_wpnav_rp(float &lateral_out, float &forward_out);
    void translate_circle_nav_rp(float &lateral_out, float &forward_out);
    void translate_pos_control_rp(float &lateral_out, float &forward_out);

    void stats_update();

    uint16_t get_pilot_speed_dn() const;

    void convert_old_parameters(void);
    bool handle_do_motor_test(mavlink_command_int_t command);
    bool init_motor_test();
    bool verify_motor_test();

    uint32_t last_do_motor_test_fail_ms = 0;
    uint32_t last_do_motor_test_ms = 0;

    bool control_check_barometer();

    // vehicle specific waypoint info helpers
    bool get_wp_distance_m(float &distance) const override;
    bool get_wp_bearing_deg(float &bearing) const override;
    bool get_wp_crosstrack_error_m(float &xtrack_error) const override;

    enum Failsafe_Action {
        Failsafe_Action_None    = 0,
        Failsafe_Action_Warn    = 1,
        Failsafe_Action_Disarm  = 2,
        Failsafe_Action_Surface = 3
    };

    static constexpr int8_t _failsafe_priorities[] = {
                                                      Failsafe_Action_Disarm,
                                                      Failsafe_Action_Surface,
                                                      Failsafe_Action_Warn,
                                                      Failsafe_Action_None,
                                                      -1 // the priority list must end with a sentinel of -1
                                                     };

    static_assert(_failsafe_priorities[ARRAY_SIZE(_failsafe_priorities) - 1] == -1,
                  "_failsafe_priorities is missing the sentinel");

    Mode *mode_from_mode_num(const Mode::Number num);
    void exit_mode(Mode *&old_flightmode, Mode *&new_flightmode);

    /** @name Flight Mode Instances
     *  @brief Individual flight mode implementations for submarine operation
     *  @{
     */
    
    /**
     * @brief Pointer to currently active flight mode instance
     * 
     * @details References the currently active flight mode object that is
     *          processing control inputs and generating vehicle commands.
     *          Used by the main control loop to execute mode-specific
     *          control algorithms and behaviors.
     */
    Mode *flightmode;
    
    /**
     * @brief Manual control mode - direct pilot control
     * 
     * @details Provides direct pilot control over all submarine axes without
     *          stabilization assistance. Pilot inputs directly command thruster
     *          outputs with minimal processing. Requires skilled pilot control
     *          but provides maximum control authority and responsiveness.
     */
    ModeManual mode_manual;
    
    /**
     * @brief Stabilize mode - attitude stabilization with pilot input
     * 
     * @details Provides attitude stabilization while allowing pilot control
     *          of desired attitudes. Automatically corrects for disturbances
     *          and maintains level flight when pilot inputs are neutral.
     *          Primary operational mode for most piloted submarine operations.
     */
    ModeStabilize mode_stabilize;
    
    /**
     * @brief Acrobatic mode - rate control for advanced maneuvering
     * 
     * @details Provides angular rate control rather than attitude control,
     *          allowing for acrobatic maneuvers and precise rate control.
     *          Pilot inputs command angular rates rather than target attitudes,
     *          enabling advanced maneuvering and aerobatic capabilities.
     */
    ModeAcro mode_acro;
    
    /**
     * @brief Altitude/depth hold mode - depth stabilization
     * 
     * @details Maintains submarine at a target depth while allowing pilot
     *          control of horizontal motion and attitude. Critical for
     *          submarine operations requiring stable depth positioning
     *          for inspection, photography, or station-keeping tasks.
     */
    ModeAlthold mode_althold;
    
    /**
     * @brief Autonomous mode - mission execution and waypoint navigation
     * 
     * @details Fully autonomous flight mode executing pre-programmed missions
     *          with waypoint navigation, automated tasks, and mission logic.
     *          Enables complex autonomous operations including surveys,
     *          inspections, and multi-point missions without pilot intervention.
     */
    ModeAuto mode_auto;
    
    /**
     * @brief Guided mode - external control system interface
     * 
     * @details Allows external systems (companion computers, GCS) to directly
     *          control submarine position and attitude through MAVLink commands.
     *          Enables integration with higher-level autonomy systems and
     *          real-time mission modifications.
     */
    ModeGuided mode_guided;
    
    /**
     * @brief Position hold mode - 3D position stabilization
     * 
     * @details Maintains submarine position in all three axes using GPS,
     *          visual odometry, or other positioning systems. Provides
     *          stable hovering capability for detailed inspections,
     *          photography, and precision operations.
     */
    ModePoshold mode_poshold;
    
    /**
     * @brief Circle mode - circular navigation patterns
     * 
     * @details Executes circular flight patterns around a specified center
     *          point with configurable radius and speed. Useful for
     *          surveillance, inspection, and systematic area coverage
     *          operations requiring circular coverage patterns.
     */
    ModeCircle mode_circle;
    
    /**
     * @brief Surface mode - automatic surface ascent
     * 
     * @details Automatically ascends submarine to water surface for GPS
     *          acquisition, communications, or emergency procedures. Critical
     *          for submarine operations requiring surface contact and
     *          emergency recovery capabilities.
     */
    ModeSurface mode_surface;
    
    /**
     * @brief Motor detection mode - thruster identification and testing
     * 
     * @details Special mode for identifying and testing individual thrusters
     *          to verify proper motor configuration and detect failures.
     *          Used during setup and maintenance to ensure proper thruster
     *          operation and correct motor mapping.
     */
    ModeMotordetect mode_motordetect;
    
    /**
     * @brief Surface tracking mode - maintain distance from surface
     * 
     * @details Uses rangefinder sensors to maintain a constant distance from
     *          the water surface or sea floor. Enables precise altitude control
     *          relative to boundaries for inspection and survey operations
     *          requiring consistent standoff distances.
     */
    ModeSurftrak mode_surftrak;
    /** @} */

    /** @name Sub-Mode Controllers
     *  @brief Secondary mode controllers for autonomous and guided operations
     *  @{
     */
    
    /**
     * @brief Auto mode sub-controller selection
     * 
     * @details Controls which specific autonomous controller is active within
     *          Auto mode, including waypoint navigation, loiter, RTL, and
     *          other autonomous behaviors. Manages transitions between
     *          different autonomous operation types.
     */
    AutoSubMode auto_mode;
    
    /**
     * @brief Guided mode sub-controller selection
     * 
     * @details Controls which specific guided controller is active within
     *          Guided mode, including position control, velocity control,
     *          attitude control, and other externally-commanded behaviors.
     *          Manages different types of external control authority.
     */
    GuidedSubMode guided_mode;
    /** @} */

#if AP_SCRIPTING_ENABLED
    ScriptButton script_buttons[4];
#endif // AP_SCRIPTING_ENABLED

public:
    /** @name Public Interface Methods
     *  @brief Public methods for external access to submarine functionality
     *  @{
     */
    
    /**
     * @brief Execute comprehensive failsafe monitoring check
     * 
     * @details Performs complete failsafe system check including all monitored
     *          failure conditions and appropriate response actions. Called from
     *          the main control loop to ensure continuous safety monitoring
     *          during all operational phases.
     *          
     *          Checks all failsafe conditions and triggers appropriate responses
     *          for detected failures including communication loss, battery issues,
     *          sensor failures, and submarine-specific safety conditions.
     * 
     * @note Called every main loop cycle for continuous safety monitoring
     * @warning Critical for maintaining submarine operational safety
     */
    void mainloop_failsafe_check();
    
    /**
     * @brief Check if rangefinder altitude data is reliable
     * 
     * @details Validates rangefinder sensor health and data quality to determine
     *          if altitude measurements are suitable for navigation and control.
     *          Critical for surface tracking, depth control, and collision
     *          avoidance operations that depend on rangefinder data.
     * 
     * @return true if rangefinder altitude data is reliable, false otherwise
     * 
     * @note Essential for rangefinder-dependent flight modes and operations
     * @warning Return value affects availability of rangefinder-based modes
     */
    bool rangefinder_alt_ok() const WARN_IF_UNUSED;
    /** @} */

    /** @name Singleton Pattern Implementation
     *  @brief Singleton access pattern for global submarine instance
     *  @{
     */
    
    /**
     * @brief Static pointer to singleton submarine instance
     * 
     * @details Private static member holding the single global instance of
     *          the Sub class. Used to implement singleton pattern ensuring
     *          only one submarine autopilot instance exists in the system.
     * 
     * @note Part of singleton pattern implementation
     */
    static Sub *_singleton;

    /**
     * @brief Get singleton submarine instance
     * 
     * @details Returns the global singleton instance of the Sub class,
     *          providing system-wide access to the submarine autopilot.
     *          Used throughout the system for accessing submarine functionality
     *          from static contexts and external modules.
     * 
     * @return Sub* Pointer to singleton submarine instance
     * 
     * @note Provides global access to submarine autopilot instance
     * @warning Returns nullptr if singleton not properly initialized
     */
    static Sub *get_singleton() {
        return _singleton;
    }
    /** @} */

#if AP_SCRIPTING_ENABLED
    /** @name Scripting Interface Methods
     *  @brief Lua scripting interface for advanced submarine control
     *  @{
     */
    
    /**
     * @brief Check if button is currently pressed (Lua scripting interface)
     * 
     * @details Checks the current press state of a script-controlled button.
     *          Provides real-time button state information to Lua scripts for
     *          implementing custom control behaviors and user interactions.
     *          
     *          Button indices use 1-based numbering for Lua compatibility
     *          (buttons 1-4) rather than C-style 0-based indexing.
     * 
     * @param[in] index Button index (1-4 for Lua compatibility)
     * @return true if button is currently pressed, false otherwise
     * 
     * @note Uses 1-based indexing for Lua scripting compatibility
     * @warning Index values outside 1-4 range may cause undefined behavior
     */
    bool is_button_pressed(uint8_t index);

    /**
     * @brief Get button press count and clear counter (Lua scripting interface)
     * 
     * @details Returns the number of button presses since last call and resets
     *          the internal counter to zero. Enables Lua scripts to detect
     *          discrete button press events for implementing click-based
     *          behaviors and state machines.
     *          
     *          Uses 1-based button indexing for Lua compatibility.
     * 
     * @param[in] index Button index (1-4 for Lua compatibility)
     * @return uint8_t Number of button presses since last call
     * 
     * @note Counter is cleared after reading to provide edge detection
     * @warning Index values outside 1-4 range may cause undefined behavior
     */
    uint8_t get_and_clear_button_count(uint8_t index);

#if AP_RANGEFINDER_ENABLED
    /**
     * @brief Get current rangefinder target distance (Lua scripting interface)
     * 
     * @details Returns the current target distance setting for surface tracking
     *          mode rangefinder operations. Enables Lua scripts to query the
     *          desired standoff distance for surface/bottom tracking operations.
     * 
     * @return float Current rangefinder target distance in centimeters
     * 
     * @note Provides read access to surface tracking target distance
     * @warning Returns invalid data if rangefinder not properly configured
     */
    float get_rangefinder_target_cm() const WARN_IF_UNUSED { return mode_surftrak.get_rangefinder_target_cm(); }
    
    /**
     * @brief Set rangefinder target distance (Lua scripting interface)
     * 
     * @details Sets the target distance for surface tracking mode rangefinder
     *          operations. Allows Lua scripts to dynamically adjust the desired
     *          standoff distance during surface/bottom tracking operations.
     * 
     * @param[in] new_target_cm New target distance in centimeters
     * @return true if target was set successfully, false if rejected
     * 
     * @note Enables dynamic control of surface tracking distance
     * @warning Invalid target distances may be rejected for safety
     */
    bool set_rangefinder_target_cm(float new_target_cm) { return mode_surftrak.set_rangefinder_target_cm(new_target_cm); }
#endif // AP_RANGEFINDER_ENABLED
    /** @} */
#endif // AP_SCRIPTING_ENABLED
};

/** @name Global System References
 *  @brief Global references to core system components
 *  @{
 */

/**
 * @brief Hardware Abstraction Layer global reference
 * 
 * @details Global constant reference to the Hardware Abstraction Layer
 *          providing access to platform-specific hardware interfaces
 *          including GPIO, timers, communication ports, and other
 *          low-level hardware functions across all supported platforms.
 * 
 * @note Provides hardware abstraction across different target platforms
 */
extern const AP_HAL::HAL& hal;

/**
 * @brief Global submarine autopilot instance
 * 
 * @details Global instance of the Sub class providing system-wide access
 *          to the submarine autopilot functionality. This is the primary
 *          submarine control object used throughout the ArduSub system.
 * 
 * @note Primary submarine autopilot instance for system-wide access
 * @see Sub::get_singleton() for singleton pattern access method
 */
extern Sub sub;
/** @} */
