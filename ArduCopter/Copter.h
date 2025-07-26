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
 * @file Copter.h
 * @brief ArduCopter Main Vehicle Class - Comprehensive Multirotor Autopilot System
 * 
 * @details This file contains the complete ArduCopter vehicle implementation, providing
 *          professional-grade autonomous multirotor control capabilities. ArduCopter is
 *          a safety-critical real-time control system supporting multiple vehicle types
 *          including traditional multirotors, helicopters, and hybrid configurations.
 * 
 * @section architecture_overview System Architecture Overview
 * 
 * The Copter class serves as the central orchestrator for all vehicle subsystems,
 * integrating attitude control, navigation, mission planning, and safety systems
 * into a coherent autonomous vehicle platform. The architecture follows a modular
 * design with hardware abstraction enabling deployment across diverse flight
 * controller platforms.
 * 
 * Key architectural components:
 * - Real-time scheduler supporting control rates up to 8kHz
 * - Extended Kalman Filter (EKF) sensor fusion for navigation
 * - Multi-layer failsafe systems with hierarchical recovery
 * - Comprehensive parameter system with persistent storage
 * - MAVLink communication protocol for ground control integration
 * 
 * @section safety_critical Safety-Critical Design Principles
 * 
 * ArduCopter prioritizes flight safety through multiple defense layers:
 * - Pre-arm safety checks validating all critical subsystems
 * - Real-time health monitoring with automatic failsafe activation
 * - Redundant sensor support with automatic failover
 * - Multiple return-to-launch (RTL) strategies for emergency recovery
 * - Comprehensive logging for post-flight analysis and debugging
 * 
 * @warning This is a safety-critical autonomous vehicle control system. Modifications
 *          must be thoroughly tested and validated. Incorrect implementation can result
 *          in vehicle loss, property damage, or personal injury.
 * 
 * @note ArduCopter supports over 1 million active installations worldwide across
 *       commercial, research, and recreational applications.
 * 
 * @author ArduPilot Development Team
 * @version 4.7+
 * @date 2024
 * @see https://ardupilot.org/copter/ for comprehensive documentation
 * @see AP_Vehicle base class for shared vehicle functionality
 * @see Technical Specification: ArduCopter System Architecture
 * 
 * Source: ArduCopter/Copter.h
 */

////////////////////////////////////////////////////////////////////////////////
// Header includes
////////////////////////////////////////////////////////////////////////////////

#include <cmath>
#include <stdio.h>
#include <stdarg.h>

#include <AP_HAL/AP_HAL.h>

// Common dependencies
#include <AP_Common/AP_Common.h>            // Common definitions and utility routines for the ArduPilot libraries
#include <AP_Common/Location.h>             // Library having the implementation of location class         
#include <AP_Param/AP_Param.h>              // A system for managing and storing variables that are of general interest to the system.
#include <StorageManager/StorageManager.h>  // library for Management for hal.storage to allow for backwards compatible mapping of storage offsets to available storage

// Application dependencies
#include <AP_Logger/AP_Logger.h>            // ArduPilot Mega Flash Memory Library
#include <AP_Math/AP_Math.h>                // ArduPilot Mega Vector/Matrix math Library
#include <AP_AccelCal/AP_AccelCal.h>        // interface and maths for accelerometer calibration
#include <AP_InertialSensor/AP_InertialSensor.h>                // ArduPilot Mega Inertial Sensor (accel & gyro) Library
#include <AP_AHRS/AP_AHRS.h>                                    // AHRS (Attitude Heading Reference System) interface library for ArduPilot
#include <AP_Mission/AP_Mission.h>                              // Mission command library
#include <AP_Mission/AP_Mission_ChangeDetector.h>               // Mission command change detection library
#include <AC_AttitudeControl/AC_AttitudeControl_Multi.h>        // Attitude control library
#include <AC_AttitudeControl/AC_AttitudeControl_Multi_6DoF.h>   // 6DoF Attitude control library
#include <AC_AttitudeControl/AC_AttitudeControl_Heli.h>         // Attitude control library for traditional helicopter
#include <AC_AttitudeControl/AC_PosControl.h>                   // Position control library
#include <AC_AttitudeControl/AC_CommandModel.h>                 // Command model library
#include <AP_Motors/AP_Motors.h>            // AP Motors library
#include <Filter/Filter.h>                  // Filter library
#include <AP_Vehicle/AP_Vehicle.h>          // needed for AHRS build
#include <AC_WPNav/AC_WPNav.h>              // ArduCopter waypoint navigation library
#include <AC_WPNav/AC_Loiter.h>             // ArduCopter Loiter Mode Library
#include <AC_WPNav/AC_Circle.h>             // circle navigation library
#include <AP_Declination/AP_Declination.h>  // ArduPilot Mega Declination Helper Library
#include <AP_RCMapper/AP_RCMapper.h>        // RC input mapping library
#include <AP_BattMonitor/AP_BattMonitor.h>  // Battery monitor library
#include <AP_LandingGear/AP_LandingGear.h>  // Landing Gear library
#include <AC_InputManager/AC_InputManager.h>        // Pilot input handling library
#include <AC_InputManager/AC_InputManager_Heli.h>   // Heli specific pilot input handling library
#include <AP_Arming/AP_Arming.h>            // ArduPilot motor arming library
#include <AP_SmartRTL/AP_SmartRTL.h>        // ArduPilot Smart Return To Launch Mode (SRTL) library
#include <AP_TempCalibration/AP_TempCalibration.h>  // temperature calibration library
#include <AC_AutoTune/AC_AutoTune_Multi.h>  // ArduCopter autotune library. support for autotune of multirotors.
#include <AC_AutoTune/AC_AutoTune_Heli.h>   // ArduCopter autotune library. support for autotune of helicopters.
#include <AP_Parachute/AP_Parachute.h>      // ArduPilot parachute release library
#include <AC_Sprayer/AC_Sprayer.h>          // Crop sprayer library
#include <AP_Avoidance/AP_Avoidance.h>      // "ADSB" avoidance library
#include <AP_ADSB/AP_ADSB.h>                // ADS-B RF based collision avoidance module library
#include <AP_Proximity/AP_Proximity.h>      // ArduPilot proximity sensor library
#include <AC_PrecLand/AC_PrecLand_config.h>
#include <AP_OpticalFlow/AP_OpticalFlow.h>
#include <AP_Winch/AP_Winch_config.h>
#include <AP_SurfaceDistance/AP_SurfaceDistance.h>

// Configuration
#include "defines.h"
#include "config.h"

#if FRAME_CONFIG == HELI_FRAME
 #define MOTOR_CLASS AP_MotorsHeli
#else
 #define MOTOR_CLASS AP_MotorsMulticopter
#endif

#if MODE_AUTOROTATE_ENABLED
 #include <AC_Autorotation/AC_Autorotation.h> // Autorotation controllers
#endif

#include "RC_Channel_Copter.h"         // RC Channel Library

#include "GCS_MAVLink_Copter.h"
#include "GCS_Copter.h"
#include "AP_Rally.h"           // Rally point library
#include "AP_Arming_Copter.h"

#include <AP_ExternalControl/AP_ExternalControl_config.h>
#if AP_EXTERNAL_CONTROL_ENABLED
#include "AP_ExternalControl_Copter.h"
#endif

#include <AP_Beacon/AP_Beacon_config.h>
#if AP_BEACON_ENABLED
 #include <AP_Beacon/AP_Beacon.h>
#endif

#if AP_AVOIDANCE_ENABLED
 #include <AC_Avoidance/AC_Avoid.h>
#endif
#if AP_OAPATHPLANNER_ENABLED
 #include <AC_WPNav/AC_WPNav_OA.h>
 #include <AC_Avoidance/AP_OAPathPlanner.h>
#endif
#if AC_PRECLAND_ENABLED
 # include <AC_PrecLand/AC_PrecLand.h>
 # include <AC_PrecLand/AC_PrecLand_StateMachine.h>
#endif
#if MODE_FOLLOW_ENABLED
 # include <AP_Follow/AP_Follow.h>
#endif
#if AP_TERRAIN_AVAILABLE
 # include <AP_Terrain/AP_Terrain.h>
#endif
#if AP_RANGEFINDER_ENABLED
 # include <AP_RangeFinder/AP_RangeFinder.h>
#endif

#include <AP_Mount/AP_Mount.h>

#include <AP_Camera/AP_Camera.h>

#if HAL_BUTTON_ENABLED
 # include <AP_Button/AP_Button.h>
#endif

#if OSD_ENABLED || OSD_PARAM_ENABLED
 #include <AP_OSD/AP_OSD.h>
#endif

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
 # include "afs_copter.h"
#endif
#if TOY_MODE_ENABLED
 # include "toy_mode.h"
#endif
#if AP_WINCH_ENABLED
 # include <AP_Winch/AP_Winch.h>
#endif
#include <AP_RPM/AP_RPM.h>

#if AP_SCRIPTING_ENABLED
#include <AP_Scripting/AP_Scripting.h>
#endif

#if AC_CUSTOMCONTROL_MULTI_ENABLED
#include <AC_CustomControl/AC_CustomControl.h>                  // Custom control library
#endif

#if AP_AVOIDANCE_ENABLED && !AP_FENCE_ENABLED
  #error AC_Avoidance relies on AP_FENCE_ENABLED which is disabled
#endif

#if AP_OAPATHPLANNER_ENABLED && !AP_FENCE_ENABLED
  #error AP_OAPathPlanner relies on AP_FENCE_ENABLED which is disabled
#endif

#if MODE_AUTOROTATE_ENABLED && !AP_RPM_ENABLED
  #error AC_Autorotation relies on AP_RPM_ENABLED which is disabled
#endif

#if HAL_ADSB_ENABLED
#include "avoidance_adsb.h"
#endif
// Local modules
#include "Parameters.h"
#if USER_PARAMS_ENABLED
#include "UserParameters.h"
#endif
#include "mode.h"

/**
 * @class Copter
 * @brief Main ArduCopter Vehicle Class - Comprehensive Multirotor Autopilot Implementation
 * 
 * @details The Copter class provides the complete implementation of ArduCopter's multirotor
 *          autopilot system, inheriting from AP_Vehicle to leverage shared autonomous vehicle
 *          infrastructure while implementing copter-specific flight control, navigation, and
 *          safety systems. This class serves as the central integration point for all
 *          subsystems required for autonomous multirotor operations.
 * 
 * @section inheritance_structure Inheritance Architecture
 * 
 * Copter inherits from AP_Vehicle, gaining access to:
 * - Core parameter management and persistent storage (AP_Param)
 * - Hardware abstraction layer (AP_HAL) for cross-platform compatibility
 * - Comprehensive logging system (AP_Logger) with multiple backends
 * - Communication protocols (MAVLink, DDS) for ground station integration
 * - Base navigation and sensor fusion infrastructure
 * 
 * @section primary_responsibilities Core System Responsibilities
 * 
 * 1. **Flight Control System Integration**
 *    - Attitude stabilization with configurable rates up to 8kHz
 *    - Position control with GPS/optical flow navigation
 *    - Motor mixing for multirotor and helicopter configurations
 *    - Real-time sensor fusion using Extended Kalman Filters
 * 
 * 2. **Safety System Management**
 *    - Multi-layer failsafe systems (radio, GPS, battery, GCS)
 *    - Pre-arm safety checks validating all critical subsystems
 *    - Emergency recovery procedures (RTL, emergency landing)
 *    - Geofencing and terrain avoidance integration
 * 
 * 3. **Autonomous Navigation**
 *    - Waypoint navigation with 3D mission execution
 *    - Terrain following and obstacle avoidance
 *    - Precision landing with visual targeting
 *    - Smart Return-to-Launch (SmartRTL) with path optimization
 * 
 * 4. **Vehicle Configuration Management**
 *    - Multi-vehicle support (multirotor, helicopter, hybrid)
 *    - Compile-time feature selection for resource optimization
 *    - Parameter validation and persistent storage
 *    - Hardware-specific optimizations and tuning
 * 
 * @section thread_safety Thread Safety and Real-Time Considerations
 * 
 * The Copter class operates in a multi-threaded real-time environment with strict
 * timing requirements. Critical path execution must complete within 2.5ms for
 * 400Hz control loops, with some systems operating at 8kHz rates.
 * 
 * Thread safety is ensured through:
 * - HAL semaphores for critical section protection
 * - Atomic operations for simple state flags
 * - Lock-free ring buffers for high-throughput data paths
 * - Priority-based scheduling with deterministic execution
 * 
 * @warning SAFETY CRITICAL: This class controls vehicle flight operations. All
 *          modifications must undergo rigorous testing and validation. Incorrect
 *          implementation may result in vehicle loss, property damage, or injury.
 * 
 * @note The extensive friend class list enables controlled access to private members
 *       while maintaining encapsulation and preventing unauthorized modification of
 *       safety-critical internal state.
 * 
 * @see AP_Vehicle for base class functionality and shared vehicle infrastructure
 * @see Parameters.h for complete parameter system documentation
 * @see mode.h for flight mode implementations and state management
 * 
 * Source: ArduCopter/Copter.h:181-1115
 */
class Copter : public AP_Vehicle {
public:
    //==============================================================================
    // FRIEND CLASS DECLARATIONS
    //==============================================================================
    // These friend declarations provide controlled access to private/protected
    // members while maintaining encapsulation boundaries for safety-critical code
    
    /**
     * @name Ground Control System Integration Friends
     * @brief Classes managing communication with ground control stations
     * @{
     */
    friend class GCS_MAVLINK_Copter;  ///< MAVLink protocol handler for copter-specific messages
    friend class GCS_Copter;          ///< Ground control system integration and telemetry management
    /// @}
    
    /**
     * @name Navigation and Mission Planning Friends
     * @brief Classes handling autonomous navigation and rally point management
     * @{
     */
    friend class AP_Rally_Copter;     ///< Rally point management for emergency landing sites
    /// @}
    
    /**
     * @name Parameter and Configuration Management Friends
     * @brief Classes managing persistent configuration and parameter storage
     * @{
     */
    friend class Parameters;          ///< Primary parameter storage class (legacy compatibility)
    friend class ParametersG2;       ///< Extended parameter storage (post-256 parameter limit)
    /// @}
    
    /**
     * @name Safety and Avoidance System Friends
     * @brief Classes implementing collision avoidance and safety monitoring
     * @{
     */
    friend class AP_Avoidance_Copter; ///< Object avoidance system integration for copter
#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    friend class AP_AdvancedFailsafe_Copter; ///< Advanced failsafe system with termination capability
#endif
    /// @}
    
    /**
     * @name Vehicle Control and Interface Friends
     * @brief Classes managing vehicle arming, RC input, and external control
     * @{
     */
    friend class AP_Arming_Copter;    ///< Pre-arm safety checks and motor arming management
#if AP_EXTERNAL_CONTROL_ENABLED
    friend class AP_ExternalControl_Copter; ///< External control interface for companion computers
#endif
    friend class ToyMode;             ///< Toy mode implementation for simplified operation
    friend class RC_Channel_Copter;   ///< Copter-specific RC channel handling
    friend class RC_Channels_Copter;  ///< Multi-channel RC input management
    /// @}
    
    /**
     * @name Vehicle Tuning and Optimization Friends
     * @brief Classes providing automatic tuning and system identification
     * @{
     */
    friend class AutoTune;            ///< Automatic PID controller tuning system
    /// @}
    
    /**
     * @name Flight Mode Implementation Friends
     * @brief All flight mode classes requiring access to vehicle state and control
     * @{
     */
    friend class Mode;                ///< Base flight mode class defining common interface
    friend class ModeAcro;            ///< Acrobatic mode for advanced pilot control
    friend class ModeAcro_Heli;       ///< Helicopter-specific acrobatic mode implementation
    friend class ModeAltHold;         ///< Altitude hold mode with manual horizontal control
    friend class ModeAuto;            ///< Autonomous mission execution mode
    friend class ModeAutoTune;        ///< Automatic controller tuning mode
    friend class ModeAvoidADSB;       ///< ADS-B collision avoidance mode
    friend class ModeBrake;           ///< Rapid deceleration and stop mode
    friend class ModeCircle;          ///< Circular flight pattern mode
    friend class ModeDrift;           ///< Drift mode for camera work and smooth flight
    friend class ModeFlip;            ///< Aerobatic flip maneuver mode
    friend class ModeFlowHold;        ///< Optical flow-based position hold mode
    friend class ModeFollow;          ///< Target following mode using external position data
    friend class ModeGuided;          ///< Ground control station guided mode
    friend class ModeLand;            ///< Autonomous landing mode with multiple strategies
    friend class ModeLoiter;          ///< GPS position hold with pilot input override
    friend class ModePosHold;         ///< Position hold with brake-to-loiter behavior
    friend class ModeRTL;             ///< Return-to-launch autonomous recovery mode
    friend class ModeSmartRTL;        ///< Intelligent RTL with path optimization
    friend class ModeSport;           ///< Sport mode with rate-limited attitude control
    friend class ModeStabilize;       ///< Basic attitude stabilization mode
    friend class ModeStabilize_Heli;  ///< Helicopter-specific stabilization mode
    friend class ModeSystemId;        ///< System identification mode for parameter tuning
    friend class ModeThrow;           ///< Throw-to-launch mode for hand launching
    friend class ModeZigZag;          ///< Zigzag pattern flight for surveying applications
    friend class ModeAutorotate;      ///< Helicopter autorotation emergency landing mode
    friend class ModeTurtle;          ///< Turtle mode for crash recovery
    /// @}
    
    /**
     * @name Autonomous Function Helper Friends
     * @brief Helper classes providing shared autonomous functionality
     * @{
     */
    friend class _AutoTakeoff;        ///< Shared takeoff functionality for Guided and Auto modes
    /// @}
    
    /**
     * @name Payload and Mission Execution Friends
     * @brief Classes managing payload operations and specialized mission functions
     * @{
     */
    friend class PayloadPlace;        ///< Precision payload placement functionality
    /// @}

    /**
     * @brief Default constructor for Copter vehicle instance
     * 
     * @details Initializes all vehicle subsystems, allocates required resources,
     *          and prepares the vehicle for operation. Constructor performs minimal
     *          initialization - main setup occurs in init_ardupilot().
     * 
     * @note Constructor does not perform hardware initialization or safety checks.
     *       Vehicle remains in disarmed state until explicit arming sequence.
     * 
     * @see init_ardupilot() for complete vehicle initialization sequence
     */
    Copter(void);

private:
    //==============================================================================
    // CORE VEHICLE PARAMETERS AND CONFIGURATION
    //==============================================================================
    
    /**
     * @brief Multi-copter specific aircraft parameters
     * 
     * @details Contains vehicle-specific parameters that define physical characteristics
     *          and operational limits for multirotor configurations. These parameters
     *          are shared across multiple control libraries and affect fundamental
     *          flight behavior including stability margins and performance limits.
     * 
     * @warning Modifying these parameters requires thorough understanding of vehicle
     *          dynamics. Incorrect values may result in vehicle instability or failure.
     * 
     * @see AP_MultiCopter class for detailed parameter definitions
     */
    AP_MultiCopter aparm;

    /**
     * @brief Primary parameter storage container (legacy compatibility)
     * 
     * @details Contains all core flight parameters maintaining backward compatibility
     *          with earlier ArduCopter versions. Limited to 256 parameters due to
     *          legacy storage format constraints.
     * 
     * @note Parameters in this class use enumeration values 0-255 for EEPROM storage
     * @see Parameters class documentation for complete parameter descriptions
     * @see ParametersG2 for extended parameters beyond 256-parameter limit
     */
    Parameters g;
    
    /**
     * @brief Extended parameter storage container (post-256 limit)
     * 
     * @details Contains newer parameters added after the 256-parameter limit was
     *          reached in the primary Parameters class. Enables continued system
     *          evolution without breaking backward compatibility.
     * 
     * @note New parameters should be added to this class unless legacy compatibility
     *       specifically requires placement in the primary Parameters class
     * @see ParametersG2 class documentation for extended parameter descriptions
     */
    ParametersG2 g2;

    //==============================================================================
    // GROUND CONTROL SYSTEM INTERFACE
    //==============================================================================
    
    /**
     * @brief MAVLink acknowledgment counter for compass motor calibration control
     * 
     * @details Used to detect acknowledgment messages from ground control stations
     *          during compass motor calibration (compassmot) procedures. The counter
     *          tracks responses to stop calibration commands, ensuring safe termination
     *          of the calibration process.
     * 
     * @note Compass motor calibration is a safety-critical procedure that measures
     *       magnetic interference from motor and ESC operation
     * @see mavlink_compassmot() for calibration implementation
     */
    uint8_t command_ack_counter;

    //==============================================================================
    // RC INPUT CONTROL SYSTEM
    //==============================================================================
    
    /**
     * @name Primary Flight Control Channels
     * @brief Core RC input channels for primary flight control axes
     * 
     * @details These pointers reference the configured RC channels for primary flight
     *          control inputs. Channel assignment is configurable through parameters
     *          to accommodate different transmitter configurations and pilot preferences.
     * 
     * @warning These channels directly control vehicle movement. Ensure proper
     *          calibration and failsafe configuration to prevent loss of control.
     * 
     * @note Channel assignment uses RCMAP parameters for flexible configuration
     * @see RC_Channel class for detailed channel functionality
     * @see rcmap member for channel mapping configuration
     * @{
     */
    RC_Channel *channel_roll;      ///< Roll axis control channel (default: channel 1)
    RC_Channel *channel_pitch;     ///< Pitch axis control channel (default: channel 2)
    RC_Channel *channel_throttle;  ///< Throttle control channel (default: channel 3)
    RC_Channel *channel_yaw;       ///< Yaw axis control channel (default: channel 4)
    /// @}

    /**
     * @brief RC channel for real-time parameter tuning
     * 
     * @details Points to the RC channel configured for in-flight parameter tuning
     *          using the TUNE_* parameters. Enables real-time adjustment of control
     *          gains and other parameters during flight for optimization and testing.
     * 
     * @warning In-flight parameter tuning can affect vehicle stability. Use with
     *          extreme caution and ensure adequate safety margins and recovery options.
     * 
     * @note Tuning channel assignment configured via TUNE parameters
     * @see tuning.cpp for parameter tuning implementation
     */
    RC_Channel *rc_tuning;

    //==============================================================================
    // FLIGHT MODE MANAGEMENT SYSTEM
    //==============================================================================
    
    /**
     * @brief Flight mode configuration array for mode switch channels
     * 
     * @details Array of parameter pointers containing the configured flight modes
     *          for each position of the flight mode switch. Provides quick access
     *          to user-configured mode sequences without parameter lookup overhead.
     * 
     * @note Array is populated during initialization from FLTMODE* parameters
     * @see update_flight_mode() for mode switching logic
     * @see Mode::Number enumeration for available flight modes
     */
    AP_Int8 *flight_modes;
    
    /**
     * @brief Number of available flight mode switch positions
     * 
     * @details Defines the total number of flight mode positions available on
     *          the configured mode switch. ArduCopter supports 6-position mode
     *          switches providing comprehensive flight mode selection capability.
     * 
     * @note This value is constant and matches the FLTMODE parameter count
     */
    const uint8_t num_flight_modes = 6;

    //==============================================================================
    // RANGEFINDER AND SURFACE TRACKING SYSTEM
    //==============================================================================
    
    /**
     * @brief Downward-facing rangefinder state management
     * 
     * @details Manages the primary downward-facing rangefinder sensor used for
     *          terrain following, precision landing, and surface tracking operations.
     *          Configured for pitch rotation -270° (downward) orientation.
     * 
     * @note Instance 0 rangefinder provides altitude-above-ground measurements
     * @see AP_SurfaceDistance for detailed sensor state management
     * @see surface_tracking for terrain following functionality
     */
    AP_SurfaceDistance rangefinder_state {ROTATION_PITCH_270, 0U};
    
    /**
     * @brief Upward-facing rangefinder state management
     * 
     * @details Manages the optional upward-facing rangefinder sensor used for
     *          ceiling detection and obstacle avoidance in confined spaces.
     *          Configured for pitch rotation +90° (upward) orientation.
     * 
     * @note Instance 1 rangefinder provides distance-to-ceiling measurements
     * @see surface_tracking for ceiling tracking functionality
     */
    AP_SurfaceDistance rangefinder_up_state {ROTATION_PITCH_90, 1U};

    /**
     * @brief Get inertially interpolated rangefinder height measurement
     * 
     * @details Retrieves rangefinder height measurement with inertial interpolation
     *          to compensate for sensor latency and vehicle motion. Uses IMU data
     *          to estimate current altitude based on historical rangefinder readings
     *          and vehicle dynamics.
     * 
     * @param[out] ret Interpolated height in centimeters above ground
     * @return true if valid interpolated height available, false otherwise
     * 
     * @note Interpolation improves altitude estimate accuracy for fast-moving vehicles
     * @warning Returns false if rangefinder data is invalid or too old for interpolation
     * 
     * @see AP_SurfaceDistance::get_height_interpolated() for implementation details
     */
    bool get_rangefinder_height_interpolated_cm(int32_t& ret) const;

#if AP_RANGEFINDER_ENABLED
    /**
     * @class SurfaceTracking
     * @brief Advanced Surface Tracking System for Terrain Following and Ceiling Avoidance
     * 
     * @details The SurfaceTracking class provides sophisticated terrain following and
     *          ceiling avoidance capabilities using rangefinder sensors. It manages
     *          vertical position offsets to maintain constant distance from detected
     *          surfaces, enabling precise terrain following and obstacle avoidance.
     * 
     * Key capabilities:
     * - Automatic ground surface following for terrain navigation
     * - Ceiling detection and avoidance for confined space operations  
     * - Smooth transition between surface tracking modes
     * - Glitch detection and recovery for robust operation
     * - Integration with existing terrain following systems
     * 
     * @warning Surface tracking requires properly calibrated rangefinder sensors.
     *          Invalid sensor data may cause erratic altitude behavior or collisions.
     * 
     * @note Compile-time enabled when AP_RANGEFINDER_ENABLED is defined
     * @see AP_RangeFinder for sensor interface implementation
     */
    class SurfaceTracking {
    public:
        /**
         * @brief Update vertical position offset for surface following
         * 
         * @details Manages the vertical offset of the position controller to maintain
         *          constant distance from the measured ground or ceiling surface. Uses
         *          rangefinder measurements to continuously adjust altitude targets,
         *          providing smooth terrain following behavior.
         * 
         * Algorithm features:
         * - Rangefinder glitch detection and filtering
         * - Smooth altitude transitions to prevent abrupt changes
         * - Surface validity checks before applying corrections
         * - Integration with existing position controller framework
         * 
         * @note Should be called at regular intervals (typically 50Hz) for smooth operation
         * @warning Requires valid rangefinder data; invalid readings are ignored
         * 
         * @see AC_PosControl for position controller integration
         */
        void update_surface_offset();

        /**
         * @brief Initialize surface tracking from external terrain following system
         * 
         * @details Initializes surface tracking when switching from terrain following
         *          to surface tracking mode (e.g., in ZigZag missions). Prevents
         *          reinitialization of already-configured altitude targets.
         * 
         * @note Called by flight modes during terrain-to-surface tracking transitions
         * @see ModeZigZag for example usage during survey missions
         */
        void external_init();

        /**
         * @brief Get target distance for data logging and analysis
         * 
         * @param[out] target_dist Target distance from surface in meters
         * @return true if valid target distance available, false otherwise
         * 
         * @details Retrieves the current target distance from the tracked surface
         *          for logging and telemetry purposes. Used for post-flight analysis
         *          and real-time monitoring of surface tracking performance.
         * 
         * @note Distance is always positive regardless of surface type (ground/ceiling)
         * @see get_dist_for_logging() for actual measured distance
         */
        bool get_target_dist_for_logging(float &target_dist) const;
        
        /**
         * @brief Get actual measured distance for data logging
         * 
         * @return Current measured distance from surface in meters
         * 
         * @details Returns the actual measured distance from the rangefinder sensor
         *          to the tracked surface. Used for logging and performance analysis
         *          of surface tracking accuracy.
         * 
         * @note Returns last valid measurement if current reading is invalid
         */
        float get_dist_for_logging() const;
        
        /**
         * @brief Invalidate logging data due to sensor failure or mode change
         * 
         * @details Marks surface tracking data as invalid for logging purposes,
         *          typically called when switching away from surface tracking modes
         *          or when sensor failures are detected.
         */
        void invalidate_for_logging() { valid_for_logging = false; }

        /**
         * @enum Surface
         * @brief Surface tracking target types
         * 
         * @details Defines the types of surfaces that can be tracked by the
         *          surface tracking system, enabling different operational modes
         *          for various mission requirements.
         */
        enum class Surface {
            NONE = 0,     ///< No surface tracking active
            GROUND = 1,   ///< Track ground surface (terrain following)
            CEILING = 2   ///< Track ceiling surface (obstacle avoidance)
        };
        
        /**
         * @brief Set the surface type to track
         * 
         * @param new_surface Surface type to track (GROUND, CEILING, or NONE)
         * 
         * @details Configures the surface tracking system to follow either ground
         *          or ceiling surfaces. Automatically handles transition logic and
         *          sensor configuration for the selected surface type.
         * 
         * @note Changing surface type triggers target reset for smooth transition
         * @see Surface enumeration for available surface types
         */
        void set_surface(Surface new_surface);
        
        /**
         * @brief Initialize surface tracking for specified surface type
         * 
         * @param surf Surface type to initialize tracking for
         * 
         * @details Initializes the surface tracking system for the specified surface
         *          type without performing full system reset. Used for rapid mode
         *          initialization during flight mode transitions.
         * 
         * @note Does not trigger target reset - assumes valid initial conditions
         */
        void init(Surface surf) { surface = surf; }

    private:
        Surface surface;                    ///< Currently tracked surface type
        uint32_t last_update_ms;            ///< System time of last altitude target update
        uint32_t last_glitch_cleared_ms;    ///< System time of last rangefinder glitch recovery
        bool valid_for_logging;             ///< True if target altitude data is valid for logging
        bool reset_target;                  ///< True if altitude target needs reset due to surface change
    } surface_tracking;
#endif

    //==============================================================================
    // SENSOR INTEGRATION SYSTEMS
    //==============================================================================
    
#if AP_RPM_ENABLED
    /**
     * @brief RPM sensor system for motor and rotor speed monitoring
     * 
     * @details Provides real-time monitoring of motor and rotor RPM for performance
     *          analysis, health monitoring, and advanced control algorithms. Critical
     *          for helicopter operations requiring rotor speed feedback and useful
     *          for multirotor efficiency optimization.
     * 
     * Key capabilities:
     * - Multiple RPM sensor support (optical, magnetic, ESC telemetry)
     * - Real-time RPM logging and telemetry
     * - Integration with autorotation systems for helicopters
     * - Motor health monitoring and failure detection
     * 
     * @note Compile-time enabled when AP_RPM_ENABLED is defined
     * @warning Helicopter autorotation mode requires functional RPM sensing
     * @see ModeAutorotate for helicopter emergency landing functionality
     */
    AP_RPM rpm_sensor;
#endif

    //==============================================================================
    // ATTITUDE AND NAVIGATION SYSTEMS
    //==============================================================================
    
    /**
     * @brief Attitude and Heading Reference System (AHRS) viewpoint manager
     * 
     * @details Provides an alternative viewpoint for the AHRS system, enabling
     *          independent attitude estimation perspectives for specialized
     *          navigation algorithms and sensor fusion approaches. Used by
     *          advanced navigation systems requiring different coordinate frames.
     * 
     * @warning SAFETY CRITICAL: Attitude estimation errors can cause vehicle
     *          instability or loss of control. Ensure proper initialization.
     * 
     * @note Pointer allows dynamic allocation based on system configuration
     * @see AP_AHRS for primary attitude reference system
     * @see AC_CustomControl for advanced control algorithm integration
     */
    AP_AHRS_View *ahrs_view;

    //==============================================================================
    // SAFETY AND ARMING SYSTEMS
    //==============================================================================
    
    /**
     * @brief Copter-specific arming and disarming management system
     * 
     * @details Comprehensive pre-flight safety check system that validates all
     *          critical vehicle subsystems before allowing motor arming. Implements
     *          multiple safety interlocks to prevent unsafe flight conditions and
     *          ensures vehicle readiness for flight operations.
     * 
     * Safety check categories:
     * - Hardware validation (sensors, actuators, power systems)
     * - Configuration verification (parameters, calibration status)
     * - Environmental conditions (GPS lock, magnetic interference)
     * - Operational readiness (mission validity, mode configuration)
     * 
     * @warning SAFETY CRITICAL: Bypassing arming checks can result in vehicle loss
     *          or injury. All safety checks serve important safety functions.
     * 
     * @note Inherits from AP_Arming with copter-specific safety extensions
     * @see AP_Arming_Copter for detailed safety check implementations
     * @see failsafe system for runtime safety monitoring
     */
    AP_Arming_Copter arming;

    //==============================================================================
    // OPTICAL NAVIGATION SYSTEMS
    //==============================================================================
    
#if AP_OPTICALFLOW_ENABLED
    /**
     * @brief Optical flow sensor system for vision-based navigation
     * 
     * @details Provides optical flow measurements for position estimation and
     *          navigation in GPS-denied environments. Enables precise hovering
     *          and translation control using visual motion detection algorithms.
     * 
     * Operational capabilities:
     * - Indoor position hold without GPS (FlowHold mode)
     * - Visual odometry integration with EKF navigation filters
     * - Backup navigation source during GPS failures
     * - Landing assistance and precision positioning
     * 
     * @note Compile-time enabled when AP_OPTICALFLOW_ENABLED is defined
     * @warning Requires adequate lighting and surface texture for reliable operation
     * @see ModeFlowHold for GPS-denied position hold implementation
     * @see EKF integration for optical flow sensor fusion
     */
    AP_OpticalFlow optflow;
#endif

    //==============================================================================
    // EXTERNAL CONTROL INTERFACES
    //==============================================================================
    
#if AP_EXTERNAL_CONTROL_ENABLED
    /**
     * @brief External control interface for companion computer integration
     * 
     * @details Provides standardized interface for external systems (companion
     *          computers, AI systems) to control vehicle behavior through
     *          validated command pathways. Enables integration with advanced
     *          autonomy systems while maintaining safety oversight.
     * 
     * Interface capabilities:
     * - Position and velocity target commands
     * - Attitude and rate control interface
     * - Mission upload and modification
     * - Parameter access with validation
     * - Safety override and monitoring
     * 
     * @note Compile-time enabled when AP_EXTERNAL_CONTROL_ENABLED is defined
     * @warning External control commands bypass pilot input - ensure proper
     *          safety monitoring and override mechanisms are implemented
     * @see AP_ExternalControl_Copter for copter-specific interface implementation
     */
    AP_ExternalControl_Copter external_control;
#endif


    //==============================================================================
    // EXTENDED KALMAN FILTER (EKF) MONITORING SYSTEM  
    //==============================================================================
    
    /**
     * @brief Timestamp of last EKF yaw reset event
     * 
     * @details Records the system time (in milliseconds) when the Extended Kalman
     *          Filter last performed a yaw angle reset. Yaw resets occur when the
     *          EKF detects compass failures or significant magnetic interference,
     *          requiring attitude reference correction.
     * 
     * @warning Frequent yaw resets indicate compass problems that can affect
     *          navigation accuracy and require attention.
     * 
     * @note Used for detecting compass-related navigation issues
     * @see check_ekf_reset() for yaw reset monitoring logic
     */
    uint32_t ekfYawReset_ms;
    
    /**
     * @brief Active EKF core identifier for multi-instance configurations
     * 
     * @details Tracks which EKF core instance is currently active when multiple
     *          navigation filters are running in parallel. Multi-core operation
     *          provides redundancy and enables automatic failover between
     *          navigation filter instances.
     * 
     * @note Value of -1 indicates no active core or single-core configuration
     * @see AP_NavEKF for multi-core navigation filter implementation
     */
    int8_t ekf_primary_core;

    //==============================================================================
    // VIBRATION MONITORING AND DETECTION SYSTEM
    //==============================================================================
    
    /**
     * @brief Vibration detection and monitoring system
     * 
     * @details Monitors vehicle vibration levels to detect mechanical problems
     *          that could affect flight performance or sensor accuracy. High
     *          vibrations can corrupt IMU readings and degrade flight control.
     * 
     * @warning High vibration levels indicate mechanical problems requiring
     *          immediate attention. Continued operation may result in degraded
     *          control or flight failure.
     * 
     * @see check_vibration() for vibration monitoring implementation
     */
    struct {
        bool high_vibes;    ///< True while high vibration levels are detected
        uint32_t start_ms;  ///< System time when high vibrations were first detected
        uint32_t clear_ms;  ///< System time when high vibrations cleared
    } vibration_check;

    //==============================================================================
    // EKF VARIANCE MONITORING AND FAILSAFE SYSTEM
    //==============================================================================
    
    /**
     * @brief Position variance low-pass filter for EKF health monitoring
     * 
     * @details Filters EKF position variance estimates to provide stable failsafe
     *          triggering. Raw EKF variances recover quickly from transient errors,
     *          so filtering prevents unnecessary failsafe activations while still
     *          detecting genuine navigation failures.
     * 
     * @note Filtered values used for failsafe decisions to avoid false triggers
     * @see ekf_check() for EKF monitoring and failsafe logic
     */
    LowPassFilterFloat pos_variance_filt;
    
    /**
     * @brief Velocity variance low-pass filter for EKF health monitoring
     * 
     * @details Filters EKF velocity variance estimates for stable failsafe operation.
     *          Complements position variance monitoring to provide comprehensive
     *          navigation health assessment and reliable failsafe triggering.
     * 
     * @note Used in conjunction with position variance for complete EKF monitoring
     */
    LowPassFilterFloat vel_variance_filt;
    
    /**
     * @brief EKF variance validity flag
     * 
     * @details Indicates whether the filtered EKF variance values are valid and
     *          can be used for failsafe decisions. Invalid variances prevent
     *          incorrect failsafe triggering during EKF initialization or reset.
     * 
     * @note Set to false during EKF initialization and reset events
     */
    bool variances_valid;
    
    /**
     * @brief Timestamp of last EKF health check execution
     * 
     * @details Records when the EKF monitoring system last performed health checks.
     *          Used to ensure regular monitoring intervals and detect monitoring
     *          system failures that could compromise safety oversight.
     * 
     * @note Timestamp in microseconds for high-resolution monitoring
     */
    uint32_t last_ekf_check_us;

    //==============================================================================
    // TAKEOFF SAFETY MONITORING SYSTEM
    //==============================================================================
    
    /**
     * @brief Timestamp of last takeoff safety warning
     * 
     * @details Records when the pilot was last warned about takeoff safety check
     *          failures. Prevents excessive warning message spam while ensuring
     *          pilots receive important safety notifications about conditions
     *          that could affect takeoff safety.
     * 
     * @note Used to throttle warning messages to reasonable frequency
     * @see takeoff_check() for takeoff safety validation
     */
    uint32_t takeoff_check_warning_ms;

    //==============================================================================
    // GROUND CONTROL SYSTEM (GCS) INTEGRATION
    //==============================================================================
    
    /**
     * @brief Ground Control Station interface implementation
     * 
     * @details Private GCS instance for copter-specific ground control station
     *          communication and telemetry management. Handles MAVLink protocol
     *          processing, parameter management, and mission coordination.
     * 
     * @warning Direct access discouraged - use gcs() accessor method for proper
     *          encapsulation and future compatibility.
     * 
     * @note Private member to enforce proper access patterns
     * @see gcs() for public access method
     */
    GCS_Copter _gcs; // avoid using this; use gcs()
    
    /**
     * @brief Ground Control Station interface accessor
     * 
     * @return Reference to the GCS interface for copter-specific operations
     * 
     * @details Provides public access to the ground control station interface
     *          while maintaining encapsulation. All GCS operations should use
     *          this accessor rather than direct member access.
     * 
     * @note Preferred method for GCS access throughout the codebase
     * @see GCS_Copter for copter-specific GCS functionality
     */
    GCS_Copter &gcs() { return _gcs; }

    //==============================================================================
    // USER CUSTOMIZATION HOOKS
    //==============================================================================
    
    /**
     * @brief User-defined custom variables for specialized applications
     * 
     * @details Provides a mechanism for users to add custom variables to the
     *          Copter class without modifying core source code. Variables are
     *          included via preprocessor directive when USERHOOK_VARIABLES is defined.
     * 
     * @note Compile-time included only when USERHOOK_VARIABLES macro is defined
     * @warning Custom variables should not interfere with core vehicle operation
     * @see UserCode.cpp for custom user hook implementations
     */
#ifdef USERHOOK_VARIABLES
# include USERHOOK_VARIABLES
#endif

    //==============================================================================
    // VEHICLE STATE AGGREGATION SYSTEM
    //==============================================================================
    
    /**
     * @brief Calculate comprehensive vehicle state bitmask
     * 
     * @return 32-bit bitmask representing current vehicle state
     * 
     * @details Generates a 32-bit bitmask that encodes various pieces of vehicle
     *          state information for logging and telemetry purposes. This replaces
     *          a legacy global variable approach with a cleaner computed state method.
     * 
     * State information includes:
     * - Arming and safety status
     * - Flight mode and operational state  
     * - Sensor health and calibration status
     * - Navigation and positioning state
     * - Failsafe and error conditions
     * 
     * @note State encoding must remain consistent for log analysis compatibility
     * @see logging system for state bitmask usage in flight data recording
     */
    uint32_t ap_value() const;

    //==============================================================================
    // CRITICAL VEHICLE STATE FLAGS STRUCTURE
    //==============================================================================
    
    /**
     * @brief Packed vehicle state flags for safety-critical status tracking
     * 
     * @details This packed structure contains boolean flags that track critical
     *          vehicle state information for safety monitoring, logging, and
     *          operational control. The structure is packed to ensure consistent
     *          memory layout for logging compatibility.
     * 
     * @warning LOGGING DEPENDENCY: The offset ordering of these variables is
     *          critical for logging system compatibility. Changing the order
     *          or removing variables will break log analysis tools.
     * 
     * @note These are legacy global-style variables that should be gradually
     *       refactored into more structured state management systems.
     * 
     * @section state_categories State Flag Categories
     * 
     * The flags are organized into several functional categories:
     * - Initialization and Setup Status (initialised, initialised_params)
     * - Arming and Safety States (pre_arm_check, auto_armed, in_arming_delay)
     * - Landing Detection (land_complete, land_complete_maybe, land_repo_active)
     * - Input and Control Status (new_radio_frame, throttle_zero, using_interlock)
     * - Navigation and GPS State (gps_glitching)
     * - Special Operations (compass_mot, motor_test, prec_land_active)
     * 
     * @see logging system for state flag usage in flight data recording
     * @see ap_value() method for state aggregation into bitmask format
     */
    struct PACKED {
        bool unused1;                        //  0 (Reserved for future use)
        bool unused_was_simple_mode_byte1;   //  1 (Legacy: Previously used for simple mode)
        bool unused_was_simple_mode_byte2;   //  2 (Legacy: Previously used for simple mode)
        
        /**
         * @brief RC input pre-arm checks completion status
         * 
         * @details True when RC input validation has completed successfully during
         *          the pre-arm check sequence. Ensures transmitter is properly
         *          configured and calibrated before allowing vehicle arming.
         * 
         * @warning SAFETY CRITICAL: Invalid RC configuration can result in loss
         *          of control. Do not bypass this check without proper validation.
         */
        bool pre_arm_rc_check;               //  3
        
        /**
         * @brief Overall pre-arm safety checks completion status
         * 
         * @details True when all required pre-arm safety checks have been completed
         *          successfully, including RC calibration, accelerometer calibration,
         *          GPS lock acquisition, and sensor validation.
         * 
         * @warning SAFETY CRITICAL: Arming without completed pre-arm checks can
         *          result in unpredictable flight behavior or crashes.
         */
        bool pre_arm_check;                  //  4
        
        /**
         * @brief Auto mission armed state flag
         * 
         * @details Prevents autonomous missions from beginning until throttle is
         *          raised above minimum, ensuring pilot readiness before mission
         *          execution. Provides additional safety layer for AUTO mode.
         * 
         * @note Automatically set true when throttle input exceeds threshold
         * @see ModeAuto for autonomous mission execution logic
         */
        bool auto_armed;                     //  5
        
        bool unused_log_started;             //  6 (Legacy: Previously used for logging status)
        
        /**
         * @brief Landing detection confirmation flag
         * 
         * @details True when the landing detector has confirmed vehicle touchdown
         *          using multiple sensor inputs and criteria. Used for automatic
         *          disarming and post-landing safety procedures.
         * 
         * @warning False positive detection can cause premature disarming during
         *          flight. Landing detection uses conservative criteria for safety.
         * 
         * @see update_land_detector() for landing detection algorithm
         * @see land_complete_maybe for less strict landing detection
         */
        bool land_complete;                  //  7
        
        /**
         * @brief New RC input data available flag
         * 
         * @details Set true when fresh PWM data from the RC receiver is available
         *          for processing. Used to coordinate RC input processing with
         *          main control loops and ensure timely response to pilot commands.
         * 
         * @note Flag is cleared after RC data processing is complete
         * @see rc_loop() for RC input processing implementation
         */
        bool new_radio_frame;                //  8
        
        bool unused_usb_connected;           //  9 (Legacy: Previously used for USB status)
        bool unused_receiver_present;        // 10 (Legacy: Previously used for receiver status)
        
        /**
         * @brief Compass motor calibration active flag
         * 
         * @details True when compass motor calibration (compassmot) procedure is
         *          currently active. During calibration, motors spin at various
         *          speeds to measure magnetic interference for compensation.
         * 
         * @warning Vehicle will move during calibration - ensure proper restraint
         *          and safety measures are in place before starting procedure.
         * 
         * @see mavlink_compassmot() for calibration procedure implementation
         */
        bool compass_mot;                    // 11
        
        /**
         * @brief Motor test mode active flag
         * 
         * @details True when individual motor testing is active, allowing ground
         *          control stations to spin individual motors for configuration
         *          verification and troubleshooting.
         * 
         * @warning Motors will spin during testing - ensure propellers are removed
         *          and adequate safety precautions are taken.
         * 
         * @see motor_test_output() for motor testing implementation
         */
        bool motor_test;                     // 12
        
        /**
         * @brief Vehicle initialization completion flag
         * 
         * @details True once init_ardupilot() has completed full vehicle
         *          initialization. Extended telemetry status is not transmitted
         *          to ground control stations until initialization is complete.
         * 
         * @note Used to prevent premature GCS communication during startup
         * @see init_ardupilot() for complete initialization sequence
         */
        bool initialised;                    // 13
        
        /**
         * @brief Probable landing detection flag (less strict criteria)
         * 
         * @details True when landing conditions are likely but not definitively
         *          confirmed. Uses less conservative criteria than land_complete
         *          for early landing detection and preparation.
         * 
         * @note Used for landing preparation and motor output reduction
         * @see land_complete for definitive landing confirmation
         */
        bool land_complete_maybe;            // 14
        
        /**
         * @brief Throttle stick at zero position flag
         * 
         * @details True when throttle stick is at zero position (debounced),
         *          indicating pilot intent for motor shutdown when not using
         *          motor interlock functionality.
         * 
         * @note Debounced input prevents false triggering from stick noise
         * @see set_throttle_zero_flag() for throttle state management
         */
        bool throttle_zero;                  // 15
        
        bool system_time_set_unused;         // 16 (Legacy: Previously used for GPS time sync)
        
        /**
         * @brief GPS glitch detection active flag
         * 
         * @details True when GPS glitching is detected and affecting navigation
         *          accuracy. Triggers alternative navigation modes and enhanced
         *          monitoring of position estimates.
         * 
         * @warning GPS glitches can cause position estimate errors leading to
         *          navigation failures. Monitor alternative position sources.
         * 
         * @see gpsglitch_check() for GPS health monitoring implementation
         */
        bool gps_glitching;                  // 17
        
        /**
         * @brief Motor interlock auxiliary switch in use flag
         * 
         * @details True when motor interlock functionality is configured and
         *          active via auxiliary switch. Provides additional safety layer
         *          by requiring explicit switch action to enable motor output.
         * 
         * @note Interlock must be enabled for motor output in addition to arming
         * @see update_using_interlock() for interlock state management
         */
        bool using_interlock;                // 18
        
        /**
         * @brief Pilot landing position override active flag
         * 
         * @details True when pilot is actively overriding the automatic landing
         *          position during precision landing or autonomous landing modes.
         *          Allows manual position correction during final approach.
         * 
         * @note Pilot override takes precedence over autonomous landing guidance
         * @see precision landing modes for override implementation
         */
        bool land_repo_active;               // 19
        
        /**
         * @brief Motor interlock switch enable request flag
         * 
         * @details True when pilot is requesting motor interlock enable via
         *          configured auxiliary switch. Used in conjunction with
         *          using_interlock flag for complete interlock management.
         * 
         * @see motor interlock system for complete safety interlock logic
         */
        bool motor_interlock_switch;         // 20
        
        /**
         * @brief Armed with motor spin delay active flag
         * 
         * @details True while vehicle is armed but waiting for motor spin delay
         *          timer to expire before allowing motor output. Provides brief
         *          pause after arming for pilot preparation.
         * 
         * @note Motors remain stopped during delay period despite armed status
         * @see arming system for delay timer configuration and management
         */
        bool in_arming_delay;                // 21
        
        /**
         * @brief Parameter system initialization complete flag
         * 
         * @details True when all system parameters have been loaded and
         *          initialized successfully. Parameter access from ground
         *          control stations is blocked until initialization completes.
         * 
         * @note GCS parameter operations require completed parameter initialization
         * @see parameter loading system for initialization sequence
         */
        bool initialised_params;             // 22
        
        bool unused_compass_init_location;   // 23 (Legacy: Previously used for compass location)
        bool unused2_aux_switch_rc_override_allowed; // 24 (Legacy: Previously used for RC override)
        
        /**
         * @brief Armed via auxiliary switch flag
         * 
         * @details True when vehicle was armed using an auxiliary switch rather
         *          than throttle-down and rudder-right stick combination. Affects
         *          arming behavior and safety procedures.
         * 
         * @note Different arming methods may have different safety implications
         * @see arming system for multiple arming method support
         */
        bool armed_with_airmode_switch;      // 25
        
        /**
         * @brief Precision landing system active flag
         * 
         * @details True when precision landing system is actively guiding the
         *          vehicle during landing approach using visual or beacon-based
         *          targeting for enhanced landing accuracy.
         * 
         * @note Precision landing overrides normal landing guidance when active
         * @see AC_PrecLand for precision landing system implementation
         */
        bool prec_land_active;               // 26
    } ap;

    //==============================================================================
    // FLIGHT BEHAVIOR CONTROL SYSTEMS
    //==============================================================================
    
    /**
     * @brief Air mode configuration for motor output behavior
     * 
     * @details Controls air mode behavior which affects motor output when throttle
     *          is at zero. Air mode maintains attitude control authority even at
     *          zero throttle by allowing motors to spin, enabling aerobatic
     *          maneuvers and improved control response.
     * 
     * Air mode states:
     * - 0: Not configured (default behavior)
     * - 1: Disabled (motors stop at zero throttle)  
     * - 2: Enabled (motors maintain minimum spin for attitude control)
     * 
     * @warning Air mode affects motor behavior during flight. Ensure proper
     *          understanding of implications before enabling in flight modes.
     * 
     * @note Air mode is particularly useful for acrobatic flight and racing
     * @see get_force_flying() for flight state determination logic
     */
    AirMode air_mode;
    
    /**
     * @brief Force flying state override flag
     * 
     * @details When true, forces the vehicle to remain in "flying" state
     *          regardless of landing detector status. Used to prevent premature
     *          motor disarming during aggressive flight maneuvers or when
     *          landing detection may be unreliable.
     * 
     * @warning Forcing flying state prevents automatic landing detection and
     *          disarming. Ensure manual disarming when flight is complete.
     * 
     * @note Typically used during acrobatic flight or when landing on
     *       irregular surfaces that may confuse landing detection
     */
    bool force_flying;

    //==============================================================================
    // FLIGHT MODE MANAGEMENT SYSTEM
    //==============================================================================
    
    /**
     * @brief Active flight mode pointer for current vehicle control behavior
     * 
     * @details Pointer to the currently active flight mode object that defines
     *          vehicle control behavior, pilot input interpretation, and autonomous
     *          navigation logic. Flight modes include stabilize, altitude hold,
     *          loiter, auto, RTL, and many specialized modes.
     * 
     * Available flight modes include:
     * - Manual modes: Stabilize, Acro, Sport, Drift
     * - Assisted modes: AltHold, Loiter, PosHold, Brake  
     * - Autonomous modes: Auto, RTL, SmartRTL, Land, Circle
     * - Specialized modes: Guided, Follow, ZigZag, FlowHold
     * 
     * @warning SAFETY CRITICAL: Flight mode directly controls vehicle behavior.
     *          Ensure proper mode validation before flight operations.
     * 
     * @note Mode changes are validated through set_mode() with safety checks
     * @see Mode base class for common flight mode interface
     * @see mode.h for complete flight mode implementations
     */
    Mode *flightmode;

    //==============================================================================
    // RC INPUT MAPPING AND CONFIGURATION
    //==============================================================================
    
    /**
     * @brief RC channel mapping configuration manager
     * 
     * @details Manages the mapping between logical control functions (roll, pitch,
     *          yaw, throttle) and physical RC channels. Enables flexible transmitter
     *          configuration to accommodate different pilot preferences and
     *          transmitter layouts.
     * 
     * Configurable mappings include:
     * - Primary control axes (roll, pitch, yaw, throttle)
     * - Flight mode selection channel
     * - Auxiliary function channels
     * - Failsafe channel assignments
     * 
     * @note Channel mapping configured via RCMAP_* parameters
     * @see RC_Channel system for detailed channel management
     * @see primary control channel pointers for mapped channel access
     */
    RCMapper rcmap;

    //==============================================================================
    // REFERENCE ALTITUDE TRACKING
    //==============================================================================
    
    /**
     * @brief Inertial navigation altitude at arming time
     * 
     * @details Records the inertial navigation altitude estimate (in meters)
     *          at the time the vehicle was armed. Used as a reference point
     *          for relative altitude calculations and altitude change monitoring
     *          during flight operations.
     * 
     * Applications:
     * - Altitude gain/loss calculations during flight
     * - Return-to-launch altitude reference
     * - Landing detection altitude threshold computation
     * - Altitude-based safety and warning systems
     * 
     * @note Updated each time the vehicle arms successfully
     * @see AHRS altitude estimation for current altitude reference
     */
    float arming_altitude_m;

    //==============================================================================
    // COMPREHENSIVE FAILSAFE MONITORING SYSTEM
    //==============================================================================
    
    /**
     * @brief Multi-layer failsafe monitoring and status tracking system
     * 
     * @details Comprehensive failsafe system monitoring multiple critical vehicle
     *          subsystems with automatic recovery actions. Each failsafe condition
     *          is independently monitored with specific detection criteria and
     *          configurable response actions to ensure flight safety.
     * 
     * @warning SAFETY CRITICAL: Failsafe systems are the last line of defense
     *          against system failures. Disabling or bypassing failsafes can
     *          result in vehicle loss, property damage, or personal injury.
     * 
     * @section failsafe_types Monitored Failsafe Conditions
     * 
     * The system monitors six primary failsafe conditions:
     * - Radio communication loss with recovery actions
     * - Ground control station communication timeout  
     * - Extended Kalman Filter navigation failures
     * - Terrain database access failures for terrain following
     * - ADS-B collision avoidance system failures
     * - Dead reckoning navigation timeout conditions
     * 
     * @note Each failsafe condition has configurable response actions including
     *       RTL, Land, SmartRTL, or emergency termination procedures
     * 
     * @see events.cpp for detailed failsafe implementation and recovery logic
     * @see FailsafeAction enumeration for available response actions
     */
    struct {
        /**
         * @brief Terrain data first failure timestamp
         * 
         * @details Records the system time (milliseconds) when terrain database
         *          access first failed. Used to calculate failure duration and
         *          determine when terrain failsafe timeout thresholds are exceeded.
         * 
         * @note Used in conjunction with terrain_last_failure_ms for duration calculation
         * @see failsafe_terrain_check() for terrain failsafe monitoring
         */
        uint32_t terrain_first_failure_ms;
        
        /**
         * @brief Terrain data most recent failure timestamp  
         * 
         * @details Records the most recent system time when terrain data access
         *          failed. Updated continuously during terrain access failures
         *          to track ongoing terrain database problems.
         * 
         * @note Difference from terrain_first_failure_ms indicates failure duration
         */
        uint32_t terrain_last_failure_ms;

        /**
         * @brief Radio failsafe detection counter
         * 
         * @details Counts consecutive iterations where throttle input is below
         *          the configured failsafe threshold value. When counter exceeds
         *          threshold, radio failsafe is triggered indicating potential
         *          loss of RC communication.
         * 
         * @note Counter is reset when valid throttle input is received
         * @see failsafe_radio_on_event() for radio failsafe activation logic
         */
        int8_t radio_counter;

        /**
         * @name Failsafe Status Flags
         * @brief Bit-packed boolean flags for efficient failsafe state tracking
         * 
         * @details Each flag represents the current status of a specific failsafe
         *          condition. Flags are packed into single bits for memory efficiency
         *          while maintaining fast access to critical safety status information.
         * 
         * @{
         */
        uint8_t radio               : 1; ///< Radio communication failsafe active
        uint8_t gcs                 : 1; ///< Ground control station failsafe active  
        uint8_t ekf                 : 1; ///< Extended Kalman Filter failsafe active
        uint8_t terrain             : 1; ///< Terrain database access failsafe active
        uint8_t adsb                : 1; ///< ADS-B collision avoidance failsafe active
        uint8_t deadreckon          : 1; ///< Dead reckoning navigation failsafe active
        /// @}
    } failsafe;

    /**
     * @brief Check if any failsafe condition is currently active
     * 
     * @return true if any monitored failsafe condition is triggered, false otherwise
     * 
     * @details Aggregates all monitored failsafe conditions into a single boolean
     *          result for quick safety status assessment. Includes both internal
     *          vehicle failsafes and external system failures like battery failsafe.
     * 
     * Monitored failsafe conditions:
     * - Radio communication loss
     * - Battery voltage/capacity failsafe (external system)
     * - Ground control station communication timeout
     * - Extended Kalman Filter navigation failure
     * - Terrain database access failure
     * - ADS-B collision avoidance system failure
     * - Dead reckoning navigation timeout
     * 
     * @warning When this returns true, vehicle may be executing emergency
     *          procedures. Monitor failsafe recovery actions and pilot override.
     * 
     * @note Battery failsafe is checked via external battery monitor system
     * @see battery.has_failsafed() for battery-specific failsafe status
     * @see failsafe_check() for comprehensive failsafe monitoring loop
     */
    bool any_failsafe_triggered() const {
        return failsafe.radio || battery.has_failsafed() || failsafe.gcs || failsafe.ekf || failsafe.terrain || failsafe.adsb || failsafe.deadreckon;
    }

    //==============================================================================
    // DEAD RECKONING NAVIGATION SYSTEM
    //==============================================================================
    
    /**
     * @brief Dead reckoning navigation state monitoring and control
     * 
     * @details Dead reckoning provides position estimation when external position
     *          sources (GPS, optical flow) are unavailable. Uses estimated airspeed
     *          and vehicle dynamics to maintain approximate position awareness for
     *          limited periods during navigation sensor failures.
     * 
     * @warning Dead reckoning accuracy degrades rapidly over time. Position
     *          estimates become increasingly unreliable and should not be used
     *          for extended navigation without external position references.
     * 
     * @note Dead reckoning is automatically activated by the EKF when position
     *       sources are lost and sufficient airspeed estimation is available
     * 
     * @see failsafe_deadreckon_check() for dead reckoning timeout monitoring
     * @see AP_NavEKF for Extended Kalman Filter dead reckoning implementation
     */
    struct {
        /**
         * @brief Dead reckoning active status flag
         * 
         * @details True when Extended Kalman Filter is using dead reckoning for
         *          position estimation due to loss of external position sources.
         *          Indicates vehicle is navigating using estimated airspeed and
         *          inertial measurements only.
         * 
         * @note Automatically set by EKF when transitioning to dead reckoning mode
         */
        bool active;
        
        /**
         * @brief Dead reckoning timeout status flag
         * 
         * @details True when dead reckoning has exceeded maximum allowed duration
         *          and EKF position/velocity estimates should no longer be trusted
         *          for navigation. Triggers dead reckoning failsafe procedures.
         * 
         * @warning When timeout occurs, position estimates are highly unreliable
         *          and vehicle should execute emergency procedures immediately.
         */
        bool timeout;
        
        /**
         * @brief Dead reckoning start timestamp
         * 
         * @details System time (milliseconds) when Extended Kalman Filter began
         *          dead reckoning navigation. Used to calculate elapsed time and
         *          determine when timeout thresholds are exceeded.
         * 
         * @note Timer starts automatically when EKF transitions to dead reckoning
         */
        uint32_t start_ms;
    } dead_reckoning;

    //==============================================================================
    // MOTOR OUTPUT AND CONTROL SYSTEM
    //==============================================================================
    
    /**
     * @brief Motor output controller for vehicle-specific configurations
     * 
     * @details Pointer to the active motor output controller that manages mixing
     *          of control commands into individual motor outputs. Controller type
     *          is determined at compile time based on vehicle configuration.
     * 
     * Vehicle-specific motor classes:
     * - AP_MotorsMulticopter: Traditional multirotor configurations (quad, hex, octo)
     * - AP_MotorsHeli: Traditional helicopter with collective pitch control
     * - AP_MotorsSingle: Single rotor helicopter configurations
     * - AP_MotorsTri: Tricopter with tilting rear motor
     * - AP_MotorsMatrix: Custom motor matrix configurations
     * 
     * Key motor controller functions:
     * - Attitude command mixing to individual motor outputs
     * - Motor output limiting and saturation protection
     * - Motor ordering and direction configuration
     * - Emergency stop and failsafe motor control
     * - ESC protocol support (PWM, DShot, OneShot)
     * 
     * @warning SAFETY CRITICAL: Motor output directly controls vehicle flight.
     *          Incorrect motor configuration can result in loss of control.
     * 
     * @note MOTOR_CLASS is a compile-time macro resolving to appropriate class
     * @see AP_Motors library for motor controller implementations
     * @see allocate_motors() for motor controller initialization
     */
    MOTOR_CLASS *motors;
    
    /**
     * @brief Motor parameter group information for parameter system integration
     * 
     * @details Pointer to parameter group information structure for the active
     *          motor controller. Enables the parameter system to manage motor-
     *          specific parameters with proper validation and storage.
     * 
     * @note Initialized during motor allocation to match selected motor class
     * @see AP_Param::GroupInfo for parameter group structure definition
     */
    const struct AP_Param::GroupInfo *motors_var_info;

    //==============================================================================
    // HOME POSITION NAVIGATION TRACKING
    //==============================================================================
    
    /**
     * @brief Current bearing to home position in centidegrees
     * 
     * @details Bearing from current vehicle position to home position stored
     *          in centidegrees (degrees * 100) for precision. Updated continuously
     *          during flight for return-to-launch navigation and pilot awareness.
     * 
     * @note Bearing is measured from North (0°) clockwise to 359.99°
     * @see home_bearing() for public access to bearing calculation
     */
    int32_t _home_bearing;
    
    /**
     * @brief Current distance to home position in centimeters
     * 
     * @details Horizontal distance from current vehicle position to home position
     *          in centimeters. Provides precise distance measurement for navigation
     *          algorithms and pilot situational awareness displays.
     * 
     * @note Distance is 2D horizontal only - does not include altitude difference
     * @see home_distance() for public access to distance calculation
     */
    uint32_t _home_distance;

    //==============================================================================
    // SIMPLE MODE FLIGHT ASSISTANCE SYSTEM
    //==============================================================================
    
    /**
     * @enum SimpleMode
     * @brief Simple mode operational states for flight assistance
     * 
     * @details Simple mode provides flight assistance by transforming pilot input
     *          relative to ground reference frame rather than vehicle orientation.
     *          Reduces pilot workload by maintaining consistent control response
     *          regardless of vehicle heading.
     * 
     * @see init_simple_bearing() for simple mode initialization
     * @see update_simple_mode() for simple mode coordinate transformation
     */
    enum class SimpleMode {
        NONE = 0,        ///< Simple mode disabled - normal aircraft-relative control
        SIMPLE = 1,      ///< Simple mode enabled - ground-relative control with fixed reference
        SUPERSIMPLE = 2, ///< Super Simple mode - ground-relative with dynamic home reference
    } simple_mode;

    /**
     * @name Simple Mode Coordinate Transformation Variables
     * @brief Trigonometric values for efficient coordinate transformation
     * 
     * @details Pre-computed sine and cosine values for the simple mode reference
     *          heading to enable efficient real-time coordinate transformation of
     *          pilot inputs from aircraft-relative to ground-relative reference frame.
     * 
     * @note Values are reset at arming or when leaving 20m radius in Super Simple mode
     * @{
     */
    float simple_cos_yaw;              ///< Cosine of simple mode reference heading
    float simple_sin_yaw;              ///< Sine of simple mode reference heading
    /// @}
    
    /**
     * @name Super Simple Mode Dynamic Reference Tracking
     * @brief Dynamic home reference tracking for Super Simple mode operation
     * 
     * @details Super Simple mode dynamically updates the reference heading based
     *          on vehicle position relative to home, providing intuitive "home-
     *          centric" control where forward always points toward home.
     * 
     * @{
     */
    int32_t super_simple_last_bearing; ///< Last calculated bearing to home in centidegrees
    float super_simple_cos_yaw;        ///< Cosine of current super simple reference heading  
    float super_simple_sin_yaw;        ///< Sine of current super simple reference heading
    /// @}

    /**
     * @brief Initial vehicle bearing at arming time
     * 
     * @details Records the vehicle's yaw bearing (in radians) at the moment of
     *          arming for reference purposes. Unlike simple mode bearings, this
     *          value is never modified and provides a stable reference to the
     *          original armed heading.
     * 
     * Applications:
     * - Return-to-launch heading reference
     * - Flight mode transition reference  
     * - Post-flight analysis and logging
     * - Mission planning bearing calculations
     * 
     * @note Bearing is in radians from North (0) clockwise
     * @see simple_cos_yaw and simple_sin_yaw for dynamic simple mode references
     */
    float initial_armed_bearing_rad;

    //==============================================================================
    // BATTERY MONITORING AND POWER MANAGEMENT SYSTEM
    //==============================================================================
    
    /**
     * @brief Comprehensive battery monitoring system with failsafe integration
     * 
     * @details Advanced battery monitoring system providing real-time voltage,
     *          current, and capacity monitoring with multi-level failsafe protection.
     *          Supports multiple battery types and configurations with configurable
     *          warning and failsafe thresholds.
     * 
     * Key monitoring capabilities:
     * - Real-time voltage and current measurement
     * - Remaining capacity estimation and fuel gauge functionality
     * - Multi-level warning system (low, critical, emergency)
     * - Temperature monitoring and thermal protection
     * - Cell-level monitoring for multi-cell batteries
     * - Power consumption logging and analysis
     * 
     * Constructor parameters:
     * - MASK_LOG_CURRENT: Enables current logging in flight data logs
     * - handle_battery_failsafe: Callback function for failsafe event handling
     * - _failsafe_priorities: Priority system for coordinating multiple failsafes
     * 
     * @warning SAFETY CRITICAL: Battery failsafe is essential for preventing
     *          deep discharge damage and ensuring safe emergency landing when
     *          battery capacity becomes insufficient for continued flight.
     * 
     * Failsafe protection levels:
     * 1. Low battery warning - reduce flight operations, plan return
     * 2. Critical battery alarm - immediate return to launch required  
     * 3. Emergency battery action - forced emergency landing procedure
     * 
     * @note Battery parameters are configured via BATT_* parameter group
     * @see handle_battery_failsafe() for failsafe response implementation
     * @see _failsafe_priorities array for failsafe coordination logic
     * @see AP_BattMonitor library for detailed battery monitoring functionality
     */
    AP_BattMonitor battery{MASK_LOG_CURRENT,
                           FUNCTOR_BIND_MEMBER(&Copter::handle_battery_failsafe, void, const char*, const int8_t),
                           _failsafe_priorities};

#if OSD_ENABLED || OSD_PARAM_ENABLED
    AP_OSD osd;
#endif

    //==============================================================================
    // ALTITUDE TRACKING AND VERTICAL NAVIGATION SYSTEM
    //==============================================================================
    
    /**
     * @brief Barometric altitude measurement in centimeters above home
     * 
     * @details Current barometric altitude measurement from the primary barometer
     *          sensor, expressed in centimeters above the home position. Provides
     *          relative altitude reference independent of GPS altitude variations
     *          and is used for altitude hold and vertical navigation functions.
     * 
     * @note Home altitude is established during arming and serves as zero reference
     * @see read_barometer() for barometric altitude measurement processing
     * @see update_altitude() for altitude data fusion and validation
     */
    int32_t baro_alt;
    
    /**
     * @brief Earth-frame acceleration filter for landing and crash detection
     * 
     * @details Low-pass filtered 3D acceleration vector in earth reference frame
     *          used by landing detector and crash detection algorithms. Filtering
     *          removes high-frequency noise while preserving crash signature
     *          characteristics and landing impact detection.
     * 
     * Filter applications:
     * - Landing detection impact signature analysis  
     * - Crash detection acceleration threshold monitoring
     * - Touchdown validation for automatic disarming
     * - Ground contact detection for landing modes
     * 
     * @note Earth frame orientation compensates for vehicle attitude changes
     * @see update_land_and_crash_detectors() for detector implementation
     */
    LowPassFilterVector3f land_accel_ef_filter;

    /**
     * @brief Filtered pilot throttle input for landing cancellation detection
     * 
     * @details Low-pass filtered pilot throttle control input used to detect
     *          when pilot is actively commanding upward thrust to cancel automatic
     *          landing procedures. Filtering prevents false triggering from
     *          control noise while maintaining responsive pilot override capability.
     * 
     * @note High throttle input during landing sequence cancels auto-landing
     * @see landing modes for pilot override implementation
     */
    LowPassFilterFloat rc_throttle_control_in_filter;

    //==============================================================================
    // 3D POSITION AND LOCATION TRACKING
    //==============================================================================
    
    /**
     * @brief Current 3D location of the vehicle
     * 
     * @details Complete 3D position information including latitude, longitude,
     *          and altitude. Altitude component is relative to home position
     *          for consistency with other altitude references throughout the system.
     * 
     * Location components:
     * - Latitude: GPS coordinate in degrees * 1E7 format
     * - Longitude: GPS coordinate in degrees * 1E7 format  
     * - Altitude: Height above home position in centimeters
     * - Reference frame: WGS84 geodetic with relative altitude
     * 
     * @note Updated continuously from navigation filter estimates
     * @see Location class for coordinate system and conversion methods
     * @see AHRS system for position estimation and sensor fusion
     */
    Location current_loc;

    //==============================================================================
    // FLIGHT CONTROL SYSTEM INTEGRATION
    //==============================================================================
    
    /**
     * @brief Attitude control system for vehicle stabilization
     * 
     * @details Core attitude control system managing vehicle stabilization across
     *          roll, pitch, and yaw axes. Implements cascaded PID control loops
     *          with rate and angle control for precise attitude tracking and
     *          disturbance rejection.
     * 
     * Control architecture:
     * - Outer loop: Angle control (roll/pitch/yaw angles)
     * - Inner loop: Rate control (angular velocities)  
     * - Motor mixing: Translates control outputs to motor commands
     * - Feedforward: Improves tracking performance and reduces lag
     * 
     * Vehicle-specific configurations:
     * - AC_AttitudeControl_Multi: Traditional multirotor control
     * - AC_AttitudeControl_Multi_6DoF: 6-DoF thrust vectoring control
     * - AC_AttitudeControl_Heli: Helicopter-specific cyclic/collective control
     * 
     * @warning SAFETY CRITICAL: Attitude control directly affects vehicle stability.
     *          Incorrect tuning or configuration can result in loss of control.
     * 
     * @note Pointer allows dynamic allocation based on vehicle configuration
     * @see AC_AttitudeControl library for detailed control implementations
     * @see run_rate_controller_main() for high-frequency control loop execution
     */
    AC_AttitudeControl *attitude_control;
    
    /**
     * @brief Attitude control parameter group information
     * 
     * @details Parameter metadata for the active attitude control system,
     *          enabling proper parameter management and validation for the
     *          selected attitude controller configuration.
     * 
     * @note Matches the allocated attitude_control instance type
     */
    const struct AP_Param::GroupInfo *attitude_control_var_info;
    
    /**
     * @brief Position control system for 3D navigation
     * 
     * @details Advanced 3D position control system providing precise position
     *          and velocity control for autonomous navigation. Implements velocity
     *          feedforward, acceleration limiting, and jerk control for smooth
     *          flight trajectories.
     * 
     * Key capabilities:
     * - 3D position and velocity target tracking
     * - Acceleration and jerk limiting for passenger comfort
     * - Velocity feedforward for improved tracking performance
     * - Terrain following integration with rangefinder input
     * - Wind compensation and disturbance rejection
     * - Configurable control gains for different flight characteristics
     * 
     * @note Integrates with attitude_control for complete flight control
     * @see AC_PosControl library for position control implementation
     */
    AC_PosControl *pos_control;
    
    /**
     * @brief Waypoint navigation controller for mission execution
     * 
     * @details Sophisticated waypoint navigation system providing smooth flight
     *          paths between mission waypoints with configurable speed and
     *          acceleration profiles. Supports complex 3D navigation including
     *          altitude changes and curved navigation paths.
     * 
     * Navigation features:
     * - S-curve trajectory generation for smooth flight paths
     * - Configurable approach speeds and turn radii
     * - Waypoint arrival detection with configurable tolerances
     * - Integration with position control for precise tracking
     * - Support for delayed waypoint sequencing
     * 
     * @see AC_WPNav library for waypoint navigation algorithms
     * @see ModeAuto for autonomous mission execution using waypoint navigation
     */
    AC_WPNav *wp_nav;
    
    /**
     * @brief Loiter navigation controller for station-keeping
     * 
     * @details Specialized navigation controller for maintaining position at
     *          a fixed location while allowing pilot input for position
     *          adjustments. Provides smooth return to center position when
     *          pilot input is released.
     * 
     * Loiter capabilities:
     * - GPS position hold with configurable drift limits
     * - Pilot input integration for manual position adjustment
     * - Smooth return to center when pilot releases controls
     * - Wind compensation and disturbance rejection
     * - Integration with terrain following systems
     * 
     * @see AC_Loiter library for loiter control implementation
     * @see ModeLoiter for GPS position hold flight mode
     */
    AC_Loiter *loiter_nav;

#if AC_CUSTOMCONTROL_MULTI_ENABLED
    AC_CustomControl custom_control{ahrs_view, attitude_control, motors, scheduler.get_loop_period_s()};
#endif

#if MODE_CIRCLE_ENABLED
    AC_Circle *circle_nav;
#endif

    // System Timers
    // --------------
    // arm_time_ms - Records when vehicle was armed. Will be Zero if we are disarmed.
    uint32_t arm_time_ms;

    // Camera
#if AP_CAMERA_ENABLED
    AP_Camera camera{MASK_LOG_CAMERA};
#endif

    // Camera/Antenna mount tracking and stabilisation stuff
#if HAL_MOUNT_ENABLED
    AP_Mount camera_mount;
#endif

#if AP_AVOIDANCE_ENABLED
    AC_Avoid avoid;
#endif

    // Rally library
#if HAL_RALLY_ENABLED
    AP_Rally_Copter rally;
#endif

    // Crop Sprayer
#if HAL_SPRAYER_ENABLED
    AC_Sprayer sprayer;
#endif

    // Parachute release
#if HAL_PARACHUTE_ENABLED
    AP_Parachute parachute;
#endif

    // Landing Gear Controller
#if AP_LANDINGGEAR_ENABLED
    AP_LandingGear landinggear;
#endif

    // terrain handling
#if AP_TERRAIN_AVAILABLE
    AP_Terrain terrain;
#endif

    // Precision Landing
#if AC_PRECLAND_ENABLED
    AC_PrecLand precland;
    AC_PrecLand_StateMachine precland_statemachine;
#endif

    // Pilot Input Management Library
    // Only used for Helicopter for now
#if FRAME_CONFIG == HELI_FRAME
    AC_InputManager_Heli input_manager;
#endif

#if HAL_ADSB_ENABLED
    AP_ADSB adsb;
#endif  // HAL_ADSB_ENABLED

#if AP_ADSB_AVOIDANCE_ENABLED
    // avoidance of adsb enabled vehicles (normally manned vehicles)
    AP_Avoidance_Copter avoidance_adsb{adsb};
#endif

    // last valid RC input time
    uint32_t last_radio_update_ms;

    // last esc calibration notification update
    uint32_t esc_calibration_notify_update_ms;

    // Top-level logic
    // setup the var_info table
    AP_Param param_loader;

#if FRAME_CONFIG == HELI_FRAME
    // Tradheli flags
    typedef struct {
        uint8_t dynamic_flight          : 1;    // 0   // true if we are moving at a significant speed (used to turn on/off leaky I terms)
        bool coll_stk_low                  ;    // 1   // true when collective stick is on lower limit
    } heli_flags_t;
    heli_flags_t heli_flags;

    int16_t hover_roll_trim_scalar_slew;
#endif

    // ground effect detector
    struct {
        bool takeoff_expected;
        bool touchdown_expected;
        uint32_t takeoff_time_ms;
        float takeoff_alt_cm;
    } gndeffect_state;

    bool standby_active;

    static const AP_Scheduler::Task scheduler_tasks[];
    static const AP_Param::Info var_info[];
    static const struct LogStructure log_structure[];

    //==============================================================================
    // ESC CALIBRATION SYSTEM CONFIGURATION
    //==============================================================================
    
    /**
     * @enum ESCCalibrationModes
     * @brief Electronic Speed Controller calibration mode options
     * 
     * @details Defines the available ESC calibration modes for configuring
     *          Electronic Speed Controllers to understand the full throttle
     *          range of the flight controller. ESC calibration ensures
     *          optimal motor response and prevents unexpected behavior.
     * 
     * @warning SAFETY CRITICAL: Remove propellers before ESC calibration.
     *          Incorrect calibration can cause motors to spin unexpectedly
     *          at high speed, resulting in serious injury or property damage.
     * 
     * @note ESC calibration is typically performed once when setting up
     *       a new vehicle or when changing ESCs
     * 
     * @see esc_calibration.cpp for calibration implementation and procedures
     */
    enum ESCCalibrationModes : uint8_t {
        /** 
         * @brief No ESC calibration mode active
         * 
         * @details Normal operation mode with no calibration procedures active.
         *          ESCs operate with previously calibrated throttle ranges.
         */
        ESCCAL_NONE = 0,
        
        /** 
         * @brief Passthrough calibration when throttle is high
         * 
         * @details Enables ESC calibration passthrough only when throttle stick
         *          is above maximum position. Provides safety by requiring
         *          deliberate high throttle input to activate calibration mode.
         *          
         * @warning Ensure throttle is at maximum before powering on ESCs
         */
        ESCCAL_PASSTHROUGH_IF_THROTTLE_HIGH = 1,
        
        /** 
         * @brief Always passthrough throttle to ESCs
         * 
         * @details Continuously passes raw throttle input directly to ESCs,
         *          bypassing flight control processing. Used for manual
         *          ESC calibration procedures that require full throttle range.
         *          
         * @warning EXTREME CAUTION: Bypasses all safety systems and throttle
         *          processing. Use only for calibration with propellers removed.
         */
        ESCCAL_PASSTHROUGH_ALWAYS = 2,
        
        /** 
         * @brief Automatic ESC calibration mode
         * 
         * @details Performs automatic ESC calibration sequence without
         *          requiring manual throttle control. System automatically
         *          sends high and low throttle signals to calibrate ESC
         *          throttle range recognition.
         *          
         * @note Simplifies calibration process but still requires propeller
         *       removal for safety during calibration sequence
         */
        ESCCAL_AUTO = 3,
        
        /** 
         * @brief ESC calibration completely disabled
         * 
         * @details Permanently disables all ESC calibration modes and
         *          procedures. Used for vehicles with pre-calibrated ESCs
         *          or when calibration is not desired.
         */
        ESCCAL_DISABLED = 9,
    };

    /**
     * @enum FailsafeAction
     * @brief Failsafe response actions for safety system activation
     * 
     * @details Defines the available actions that can be taken when failsafe
     *          conditions are detected. Actions are prioritized by severity
     *          with TERMINATE being the highest priority emergency response
     *          and NONE being the lowest priority (warnings only).
     * 
     * @warning SAFETY CRITICAL: Failsafe actions are autonomous responses to
     *          system failures. Ensure all actions are properly configured
     *          and tested before flight operations.
     * 
     * @note Actions are executed in priority order defined by _failsafe_priorities
     * @see _failsafe_priorities array for complete priority hierarchy
     * @see do_failsafe_action() for failsafe action execution implementation
     */
    enum class FailsafeAction : uint8_t {
        /** 
         * @brief No automatic action, continue normal operation
         * 
         * @details Continue current flight mode with warning notifications.
         *          Pilot retains full control but receives alerts about
         *          the detected failsafe condition via telemetry and audio/visual cues.
         */
        NONE               = 0,
        
        /** 
         * @brief Emergency landing at current location
         * 
         * @details Immediately initiate controlled descent and landing at
         *          the current vehicle position. Used when returning to launch
         *          is not possible or safe due to system limitations.
         *          
         * @warning Vehicle will land at current location regardless of
         *          suitability. Ensure emergency landing areas are clear.
         */
        LAND               = 1,
        
        /** 
         * @brief Return to launch location and land
         * 
         * @details Navigate to the recorded home/launch position and perform
         *          automatic landing. Provides the safest recovery option
         *          when navigation systems are functional and launch area is clear.
         */
        RTL                = 2,
        
        /** 
         * @brief Smart return using stored path data
         * 
         * @details Return to launch using stored flight path data to avoid
         *          obstacles and navigate around known terrain features.
         *          Falls back to standard RTL if SmartRTL path data unavailable.
         *          
         * @note Requires SmartRTL path logging to be active during flight
         */
        SMARTRTL           = 3,
        
        /** 
         * @brief Smart return with immediate landing capability
         * 
         * @details Attempt SmartRTL navigation but fall back to immediate
         *          landing if SmartRTL is not available or fails during execution.
         *          Provides balanced approach between optimal return and safety.
         */
        SMARTRTL_LAND      = 4,
        
        /** 
         * @brief Immediate motor termination
         * 
         * @details Immediately cut all motor output for critical safety situations.
         *          Used only for the most severe failures where continued flight
         *          poses unacceptable risk to people or property.
         *          
         * @warning EXTREME ACTION: Vehicle will crash immediately. Only use
         *          when flight continuation poses greater risk than crash.
         */
        TERMINATE          = 5,
        
        /** 
         * @brief Execute mission landing sequence
         * 
         * @details Trigger autonomous landing sequence using mission DO_LAND_START
         *          command if available. Integrates with mission planning for
         *          coordinated emergency response during autonomous operations.
         */
        AUTO_DO_LAND_START = 6,
        
        /** 
         * @brief Brake and land sequence
         * 
         * @details First apply aggressive braking to stop horizontal motion,
         *          then initiate controlled landing. Provides controlled
         *          response for situations requiring immediate velocity reduction.
         */
        BRAKE_LAND         = 7
    };

    /**
     * @enum FailsafeOption
     * @brief Failsafe behavior modification flags
     * 
     * @details Bit flags that modify standard failsafe behavior based on
     *          flight conditions and operational context. These options provide
     *          flexibility in failsafe response while maintaining safety margins.
     * 
     * @warning Use failsafe options carefully. Modifying standard failsafe
     *          behavior may reduce safety margins in emergency situations.
     * 
     * @note Multiple options can be combined using bitwise OR operations
     * @see failsafe_option() method for checking if specific options are enabled
     */
    enum class FailsafeOption {
        /** 
         * @brief Continue RC failsafe mission in AUTO mode
         * 
         * @details When RC communication is lost during AUTO mode, continue
         *          the current autonomous mission instead of triggering standard
         *          failsafe actions. Mission continues until completed or another
         *          failsafe condition occurs.
         *          
         * @note Requires healthy navigation and mission systems for safe operation
         */
        RC_CONTINUE_IF_AUTO             = (1<<0),   // 1
        
        /** 
         * @brief Continue GCS failsafe mission in AUTO mode
         * 
         * @details When ground control station communication is lost during
         *          AUTO mode, continue the current autonomous mission instead
         *          of triggering standard failsafe actions.
         *          
         * @note Vehicle will complete mission autonomously without GCS oversight
         */
        GCS_CONTINUE_IF_AUTO            = (1<<1),   // 2
        
        /** 
         * @brief Continue RC failsafe in GUIDED mode
         * 
         * @details When RC communication is lost during GUIDED mode, continue
         *          current guided commands instead of triggering failsafe.
         *          Useful for companion computer control where RC is backup only.
         */
        RC_CONTINUE_IF_GUIDED           = (1<<2),   // 4
        
        /** 
         * @brief Continue operation during landing sequences
         * 
         * @details Suppress certain failsafe actions when vehicle is in
         *          landing phase to prevent interruption of critical landing
         *          procedures. Allows landing to complete safely.
         */
        CONTINUE_IF_LANDING             = (1<<3),   // 8
        
        /** 
         * @brief Continue GCS failsafe with pilot control available
         * 
         * @details When GCS communication is lost but pilot has RC control,
         *          continue current operation instead of triggering automatic
         *          failsafe actions. Assumes pilot can maintain safe control.
         */
        GCS_CONTINUE_IF_PILOT_CONTROL   = (1<<4),   // 16
        
        /** 
         * @brief Release gripper during failsafe activation
         * 
         * @details Automatically release payload gripper when failsafe conditions
         *          are detected. Reduces vehicle weight and removes potential
         *          entanglement hazards during emergency procedures.
         *          
         * @warning Payload will be dropped immediately upon failsafe activation
         */
        RELEASE_GRIPPER                 = (1<<5),   // 32
    };


    /**
     * @enum FlightOption
     * @brief Flight behavior modification options
     * 
     * @details Bit flags that modify standard flight behavior and safety
     *          monitoring systems. These options allow customization of
     *          vehicle behavior for specialized applications while maintaining
     *          core flight control functionality.
     * 
     * @warning Disabling safety systems increases risk of vehicle damage
     *          or loss. Use flight options only when operationally required
     *          and with full understanding of safety implications.
     * 
     * @note Multiple options can be combined using bitwise OR operations
     * @see option_is_enabled() method for checking if specific options are active
     * @see g2.flight_options parameter for configuration storage
     */
    enum class FlightOption : uint32_t {
        /** 
         * @brief Disable thrust loss detection and warnings
         * 
         * @details Disables the thrust loss detection system that monitors
         *          motor output effectiveness and warns of potential motor
         *          or propeller failures. Use when operating in conditions
         *          where false alarms are expected (e.g., testing, unusual loads).
         *          
         * @warning Disabling thrust loss detection removes important safety
         *          monitoring. Vehicle may not detect motor/propeller failures.
         */
        DISABLE_THRUST_LOSS_CHECK     = (1<<0),   // 1
        
        /** 
         * @brief Disable yaw imbalance warnings
         * 
         * @details Disables warnings for yaw control imbalance that may
         *          indicate motor failure or propeller damage. Useful for
         *          asymmetric vehicle configurations or specialized operations
         *          where yaw imbalance is expected.
         *          
         * @warning May mask early signs of motor or propeller problems
         */
        DISABLE_YAW_IMBALANCE_WARNING = (1<<1),   // 2
        
        /** 
         * @brief Release gripper when thrust loss detected
         * 
         * @details Automatically releases payload gripper when thrust loss
         *          is detected, reducing vehicle weight and potentially
         *          improving recovery chances. Trades payload for vehicle safety.
         *          
         * @warning Payload will be dropped immediately when thrust loss detected
         * @note Requires gripper system integration for automatic release
         */
        RELEASE_GRIPPER_ON_THRUST_LOSS = (1<<2),  // 4
    };

    /**
     * @enum FastRateType
     * @brief Fast rate attitude controller operation modes
     * 
     * @details Defines the operational modes for the fast-rate attitude
     *          controller that can run at frequencies up to 8kHz for
     *          improved control performance and disturbance rejection.
     *          Higher control rates provide better performance but require
     *          additional computational resources.
     * 
     * @note Fast rate controller requires compatible hardware and sufficient
     *       CPU performance to maintain real-time operation
     * @see get_fast_rate_type() for current fast rate configuration
     * @see g2.att_enable parameter for fast rate configuration
     */
    enum class FastRateType : uint8_t {
        /** 
         * @brief Fast rate controller disabled
         * 
         * @details Standard attitude control loop rates (typically 400Hz).
         *          Provides good performance with minimal CPU overhead.
         *          Suitable for most applications and hardware configurations.
         */
        FAST_RATE_DISABLED            = 0,
        
        /** 
         * @brief Dynamic fast rate based on system load
         * 
         * @details Automatically enables fast rate control when system has
         *          sufficient computational headroom and disables during
         *          high CPU load conditions. Provides optimal performance
         *          while maintaining system stability.
         *          
         * @note System continuously monitors CPU load and adjusts rate accordingly
         */
        FAST_RATE_DYNAMIC             = 1,
        
        /** 
         * @brief Fixed fast rate when armed
         * 
         * @details Enables fast rate control only when vehicle is armed
         *          and ready for flight. Conserves CPU resources during
         *          ground operations while providing maximum performance
         *          during flight.
         */
        FAST_RATE_FIXED_ARMED         = 2,
        
        /** 
         * @brief Fixed fast rate always enabled
         * 
         * @details Fast rate control always active regardless of arm state
         *          or system load. Provides maximum control performance
         *          but requires sufficient CPU resources at all times.
         *          
         * @warning May cause system instability on resource-constrained hardware
         */
        FAST_RATE_FIXED               = 3,
    };

    /**
     * @brief Get current fast rate attitude controller configuration
     * 
     * @return Current fast rate controller mode
     * 
     * @details Returns the currently configured fast rate attitude controller
     *          mode based on the g2.att_enable parameter setting. The fast
     *          rate controller can operate at higher frequencies for improved
     *          control performance and disturbance rejection.
     * 
     * @note Configuration controlled via g2.att_enable parameter
     * @see FastRateType enum for available fast rate modes
     * @see g2.att_enable parameter for configuration options
     */
    FastRateType get_fast_rate_type() const { return FastRateType(g2.att_enable.get()); }

    /**
     * @brief Check if flight option is enabled for this vehicle
     * 
     * @param option Flight option to check from FlightOption enum
     * @return true if specified option is enabled, false otherwise
     * 
     * @details Checks whether a specific flight behavior modification option
     *          is currently enabled based on the g2.flight_options parameter
     *          bitmask. Flight options allow customization of vehicle behavior
     *          for specialized applications.
     * 
     * @note Multiple options can be enabled simultaneously via bitmask
     * @see FlightOption enum for available behavior modification options
     * @see g2.flight_options parameter for configuration storage
     * 
     * Usage example:
     * @code
     * if (option_is_enabled(FlightOption::DISABLE_THRUST_LOSS_CHECK)) {
     *     // Skip thrust loss monitoring
     * }
     * @endcode
     */
    bool option_is_enabled(FlightOption option) const {
        return (g2.flight_options & uint32_t(option)) != 0;
    }

    /**
     * @brief Failsafe action priority hierarchy for emergency response coordination
     * 
     * @details Defines the priority order for failsafe actions when multiple
     *          failsafe conditions occur simultaneously. Higher priority actions
     *          (lower index values) override lower priority actions to ensure
     *          the most appropriate emergency response is executed.
     * 
     * Priority hierarchy (highest to lowest):
     * 1. TERMINATE - Immediate motor shutdown for critical safety situations
     * 2. LAND - Emergency landing at current location when navigation compromised  
     * 3. RTL - Return to launch location with automatic landing
     * 4. SMARTRTL_LAND - Smart return with landing fallback option
     * 5. SMARTRTL - Smart return using stored path data
     * 6. NONE - Warning only with continued normal operation
     * 
     * @warning SAFETY CRITICAL: Modifying priority order affects emergency
     *          response behavior. Ensure any changes maintain appropriate
     *          safety margins and response escalation.
     * 
     * @note Array is terminated with -1 sentinel value for validation
     * @see do_failsafe_action() for failsafe action execution logic
     * @see FailsafeAction enum for detailed action descriptions
     */
    static constexpr int8_t _failsafe_priorities[] = {
                                                      (int8_t)FailsafeAction::TERMINATE,
                                                      (int8_t)FailsafeAction::LAND,
                                                      (int8_t)FailsafeAction::RTL,
                                                      (int8_t)FailsafeAction::SMARTRTL_LAND,
                                                      (int8_t)FailsafeAction::SMARTRTL,
                                                      (int8_t)FailsafeAction::NONE,
                                                      -1 // the priority list must end with a sentinel of -1
                                                     };

    /** @brief Index of LAND action in failsafe priority array for quick reference */
    #define FAILSAFE_LAND_PRIORITY 1
    
    /** @brief Compile-time validation that LAND priority index matches array content */
    static_assert(_failsafe_priorities[FAILSAFE_LAND_PRIORITY] == (int8_t)FailsafeAction::LAND,
                  "FAILSAFE_LAND_PRIORITY must match the entry in _failsafe_priorities");
    
    /** @brief Compile-time validation that priority array is properly terminated */
    static_assert(_failsafe_priorities[ARRAY_SIZE(_failsafe_priorities) - 1] == -1,
                  "_failsafe_priorities is missing the sentinel");



    //==============================================================================
    // VEHICLE STATE MANAGEMENT (Source: ArduCopter/AP_State.cpp)
    //==============================================================================
    
    /**
     * @brief Set autonomous mission auto-armed state
     * 
     * @param b true to enable auto-armed state, false to disable
     * 
     * @details Controls the auto-armed flag that prevents autonomous missions
     *          from beginning until pilot raises throttle above minimum.
     *          Safety feature ensures pilot readiness before mission execution.
     * 
     * @note Auto-armed state affects autonomous mission behavior only
     * @see ap.auto_armed flag for current state
     * @warning Mission execution blocked until auto-armed condition cleared
     */
    void set_auto_armed(bool b);
    
    /**
     * @brief Set vehicle simple/supersimple mode configuration
     * 
     * @param b Simple mode setting (NONE, SIMPLE, SUPERSIMPLE)
     * 
     * @details Updates the vehicle's simple mode configuration which modifies
     *          pilot input interpretation to simplify control for novice pilots.
     *          Simple mode transforms pilot inputs relative to initial heading
     *          rather than current vehicle orientation.
     * 
     * @see SimpleMode enum for available simple mode options
     * @see simple_mode member variable for current configuration
     * @note Simple mode affects RC input processing and flight control behavior
     */
    void set_simple_mode(SimpleMode b);
    
    /**
     * @brief Set radio communication failsafe state
     * 
     * @param b true to activate radio failsafe, false to clear
     * 
     * @details Updates the radio failsafe flag indicating loss of RC transmitter
     *          communication. Triggers configured failsafe actions when activated
     *          and restores normal operation when cleared.
     * 
     * @see failsafe.radio flag for current radio failsafe status
     * @see failsafe_radio_on_event() for failsafe activation handling
     * @see failsafe_radio_off_event() for failsafe recovery handling
     * @warning Radio failsafe activation triggers autonomous emergency actions
     */
    void set_failsafe_radio(bool b);
    
    /**
     * @brief Set ground control station failsafe state  
     * 
     * @param b true to activate GCS failsafe, false to clear
     * 
     * @details Updates the GCS failsafe flag indicating loss of ground control
     *          station communication. Triggers configured failsafe actions
     *          based on flight mode and failsafe option settings.
     * 
     * @see failsafe.gcs flag for current GCS failsafe status
     * @see failsafe_gcs_on_event() for failsafe activation handling
     * @see failsafe_gcs_off_event() for failsafe recovery handling
     * @note GCS failsafe behavior modified by FailsafeOption configuration
     */
    void set_failsafe_gcs(bool b);
    
    /**
     * @brief Update motor interlock usage state based on RC configuration
     * 
     * @details Checks RC channel configuration to determine if motor interlock
     *          functionality is being used and updates the using_interlock flag.
     *          Motor interlock provides additional safety layer requiring
     *          explicit pilot action to enable motor operation.
     * 
     * @see ap.using_interlock flag for current interlock usage status
     * @see ap.motor_interlock_switch for current interlock switch position
     * @note Interlock usage affects arming procedures and motor output logic
     */
    void update_using_interlock();

    //==============================================================================
    // PUBLIC INTERFACE METHODS
    //==============================================================================
    
    //--------------------------------------------------------------------------
    // VEHICLE LIFECYCLE AND SCHEDULER MANAGEMENT
    //--------------------------------------------------------------------------
    
    /**
     * @brief Get vehicle-specific scheduler task configuration
     * 
     * @param[out] tasks Pointer to scheduler task array for this vehicle type
     * @param[out] task_count Number of tasks in the scheduler array
     * @param[out] log_bit Bitmask for enabling task execution logging
     * 
     * @details Provides the AP_Scheduler with vehicle-specific task definitions
     *          including execution frequencies, priorities, and time budgets.
     *          ArduCopter implements a sophisticated multi-rate scheduler supporting
     *          control rates from 1Hz to 8kHz with deterministic execution.
     * 
     * Task categories returned:
     * - Critical flight control (400-8000Hz): Attitude stabilization, motor output
     * - Navigation and guidance (50-400Hz): Position control, waypoint navigation  
     * - Sensor processing (10-400Hz): IMU, GPS, barometer, compass data processing
     * - Communication (1-50Hz): MAVLink telemetry, ground station communication
     * - Auxiliary systems (1-10Hz): Logging, parameter updates, health monitoring
     * 
     * @note Task array is statically defined in scheduler_tasks[] member
     * @warning Modifying task definitions affects real-time performance and
     *          flight safety. Changes require thorough testing and validation.
     * 
     * @see AP_Scheduler for task scheduling framework implementation
     * @see scheduler_tasks[] for complete task definitions and priorities
     * @see Copter.cpp for detailed task implementation
     * 
     * Source: ArduCopter/Copter.cpp:89-200+ (Scheduler task array definition)
     */
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                             uint8_t &task_count,
                             uint32_t &log_bit) override;
    //--------------------------------------------------------------------------
    // SCRIPTING AND EXTERNAL CONTROL INTERFACES
    //--------------------------------------------------------------------------
    
#if AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED
#if MODE_GUIDED_ENABLED
    /**
     * @brief Set target location for autonomous navigation
     * 
     * @param target_loc Desired target location with latitude, longitude, and altitude
     * @return true if target was accepted and navigation initiated, false otherwise
     * 
     * @details Commands the vehicle to autonomously navigate to the specified
     *          location using guided flight mode. Validates target location for
     *          safety constraints including geofence boundaries, altitude limits,
     *          and feasibility checks before accepting the command.
     * 
     * Target validation includes:
     * - Geofence boundary compliance
     * - Maximum altitude and range limits
     * - Terrain clearance and obstacle avoidance
     * - Navigation system health and GPS availability
     * - Flight mode compatibility and state validation
     * 
     * @warning Vehicle will navigate autonomously to target location. Ensure
     *          target is safe and obstacles are clear along flight path.
     * 
     * @note Requires GPS lock and healthy navigation system for safe operation
     * @note Only available when MODE_GUIDED_ENABLED is compiled in
     * 
     * @see ModeGuided for guided flight mode implementation
     * @see Location class for coordinate system and validation methods
     * 
     * Source: ModeGuided implementation in ArduCopter/mode_guided.cpp
     */
    bool set_target_location(const Location& target_loc) override;
    
    /**
     * @brief Initiate autonomous takeoff to specified altitude
     * 
     * @param alt Target takeoff altitude in meters above current position
     * @return true if takeoff was initiated successfully, false otherwise
     * 
     * @details Commands the vehicle to perform an autonomous takeoff to the
     *          specified altitude using guided flight mode. Implements a safe
     *          takeoff sequence with altitude-only control initially, then
     *          transitions to full position control once navigation altitude
     *          is reached.
     * 
     * Takeoff sequence phases:
     * 1. Pre-takeoff validation (arming, sensors, clearance)
     * 2. Initial altitude climb with minimal horizontal movement
     * 3. Transition to full 3D position control at navigation altitude
     * 4. Completion notification when target altitude is reached
     * 
     * Safety features:
     * - Minimum and maximum altitude validation
     * - Obstacle clearance verification using rangefinder data
     * - Abort capability if critical failures detected during takeoff
     * - Automatic fallback to manual control if takeoff fails
     * 
     * @warning Ensure adequate clearance above takeoff location. Vehicle will
     *          climb vertically with limited horizontal position control initially.
     * 
     * @note Altitude is relative to current position, not absolute altitude
     * @note Only available when MODE_GUIDED_ENABLED is compiled in
     * 
     * @see _AutoTakeoff class for shared takeoff functionality implementation
     * @see ModeGuided::do_user_takeoff() for guided mode takeoff integration
     * 
     * Source: ArduCopter/mode_guided.cpp and shared _AutoTakeoff implementation
     */
    bool start_takeoff(const float alt) override;
#endif // MODE_GUIDED_ENABLED
#endif // AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED

#if AP_SCRIPTING_ENABLED
#if MODE_GUIDED_ENABLED
    /**
     * @brief Get current target location for navigation monitoring
     * 
     * @param[out] target_loc Current navigation target location
     * @return true if valid target location retrieved, false otherwise
     * 
     * @details Retrieves the current autonomous navigation target location
     *          from the guided flight mode controller. Used by scripts and
     *          external systems to monitor navigation progress and validate
     *          current guidance commands.
     * 
     * @note Returns false if vehicle is not in guided mode or no target is set
     * @see set_target_location() for setting navigation targets
     */
    bool get_target_location(Location& target_loc) override;
    
    /**
     * @brief Update navigation target from old location to new location
     * 
     * @param old_loc Previous target location for validation
     * @param new_loc New target location to navigate toward
     * @return true if target update was accepted, false otherwise
     * 
     * @details Safely updates the navigation target by validating the old
     *          location matches current target before applying the new target.
     *          Prevents race conditions in multi-threaded control systems.
     * 
     * @note Atomic operation ensures navigation consistency during updates
     */
    bool update_target_location(const Location &old_loc, const Location &new_loc) override;
    
    /**
     * @brief Set 3D position target in North-East-Down coordinate frame
     * 
     * @param target_pos Target position vector in NED frame (meters)
     * @param use_yaw Enable yaw angle control
     * @param yaw_deg Target yaw angle in degrees (if use_yaw true)
     * @param use_yaw_rate Enable yaw rate control instead of angle
     * @param yaw_rate_degs Target yaw rate in degrees/second (if use_yaw_rate true)
     * @param yaw_relative Yaw angle relative to current heading (if use_yaw true)
     * @param terrain_alt Position altitude is terrain-relative (requires rangefinder)
     * @return true if target was accepted, false otherwise
     * 
     * @details Advanced position control interface providing precise 3D position
     *          targeting with flexible yaw control options. Supports both absolute
     *          and relative positioning with optional terrain-following capability.
     * 
     * @warning Terrain-relative altitude requires functional rangefinder sensor
     * @note NED frame: North=+X, East=+Y, Down=+Z (positive down)
     */
    bool set_target_pos_NED(const Vector3f& target_pos, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative, bool terrain_alt) override;
    
    /**
     * @brief Set combined position and velocity targets in NED frame
     * 
     * @param target_pos Target position vector in meters (NED frame)
     * @param target_vel Target velocity vector in m/s (NED frame)
     * @return true if targets were accepted, false otherwise
     * 
     * @details Provides simultaneous position and velocity targeting for smooth
     *          trajectory following. Velocity feedforward improves tracking
     *          performance and reduces position lag during dynamic maneuvers.
     * 
     * @note Velocity targets provide feedforward for improved tracking accuracy
     */
    bool set_target_posvel_NED(const Vector3f& target_pos, const Vector3f& target_vel) override;
    
    /**
     * @brief Set position, velocity, and acceleration targets with yaw control
     * 
     * @param target_pos Target position vector in meters (NED frame)
     * @param target_vel Target velocity vector in m/s (NED frame)  
     * @param target_accel Target acceleration vector in m/s² (NED frame)
     * @param use_yaw Enable yaw angle control
     * @param yaw_deg Target yaw angle in degrees (if use_yaw true)
     * @param use_yaw_rate Enable yaw rate control instead of angle
     * @param yaw_rate_degs Target yaw rate in degrees/second (if use_yaw_rate true)
     * @param yaw_relative Yaw angle relative to current heading (if use_yaw true)
     * @return true if targets were accepted, false otherwise
     * 
     * @details Most advanced position control interface providing complete motion
     *          specification with acceleration feedforward for precise trajectory
     *          tracking. Enables smooth execution of complex flight paths with
     *          optimal tracking performance.
     * 
     * @note Acceleration feedforward significantly improves trajectory accuracy
     * @warning High acceleration targets may exceed vehicle physical limits
     */
    bool set_target_posvelaccel_NED(const Vector3f& target_pos, const Vector3f& target_vel, const Vector3f& target_accel, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative) override;
    
    /**
     * @brief Set velocity target for direct velocity control
     * 
     * @param vel_ned Target velocity vector in m/s (NED frame)
     * @return true if velocity target was accepted, false otherwise
     * 
     * @details Pure velocity control mode for applications requiring direct
     *          velocity commands without position feedback. Useful for manual
     *          control translation to velocity commands or dynamic obstacle
     *          avoidance requiring immediate velocity changes.
     * 
     * @note Position will drift over time without position feedback
     * @warning Continuous monitoring required to prevent position drift
     */
    bool set_target_velocity_NED(const Vector3f& vel_ned) override;
    
    /**
     * @brief Set velocity and acceleration targets with yaw control
     * 
     * @param target_vel Target velocity vector in m/s (NED frame)
     * @param target_accel Target acceleration vector in m/s² (NED frame)
     * @param use_yaw Enable yaw angle control
     * @param yaw_deg Target yaw angle in degrees (if use_yaw true)
     * @param use_yaw_rate Enable yaw rate control instead of angle
     * @param yaw_rate_degs Target yaw rate in degrees/second (if use_yaw_rate true)
     * @param relative_yaw Yaw angle relative to current heading (if use_yaw true)
     * @return true if targets were accepted, false otherwise
     * 
     * @details Velocity control with acceleration feedforward for improved
     *          tracking performance during dynamic maneuvers. Combines velocity
     *          targeting with acceleration hints for optimal trajectory execution.
     */
    bool set_target_velaccel_NED(const Vector3f& target_vel, const Vector3f& target_accel, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool relative_yaw) override;
    
    /**
     * @brief Set attitude angles with climb rate control
     * 
     * @param roll_deg Target roll angle in degrees
     * @param pitch_deg Target pitch angle in degrees  
     * @param yaw_deg Target yaw angle in degrees
     * @param climb_rate_ms Target climb rate in m/s (positive = climb)
     * @param use_yaw_rate Enable yaw rate control instead of angle
     * @param yaw_rate_degs Target yaw rate in degrees/second (if use_yaw_rate true)
     * @return true if targets were accepted, false otherwise
     * 
     * @details Direct attitude control interface for applications requiring
     *          specific vehicle orientation with vertical rate control. Provides
     *          manual-like control authority through scripting interfaces.
     * 
     * @warning Direct attitude control bypasses position hold - vehicle will
     *          drift horizontally based on attitude commands and wind conditions
     * @note Climb rate is earth-frame vertical velocity (independent of attitude)
     */
    bool set_target_angle_and_climbrate(float roll_deg, float pitch_deg, float yaw_deg, float climb_rate_ms, bool use_yaw_rate, float yaw_rate_degs) override;
    
    /**
     * @brief Set angular rate and throttle commands for direct control
     * 
     * @param roll_rate_dps Target roll rate in degrees/second
     * @param pitch_rate_dps Target pitch rate in degrees/second
     * @param yaw_rate_dps Target yaw rate in degrees/second
     * @param throttle Throttle command (0.0 to 1.0 range)
     * @return true if commands were accepted, false otherwise
     * 
     * @details Lowest-level control interface providing direct angular rate
     *          and throttle commands similar to manual flight modes. Enables
     *          precise control for acrobatic maneuvers and specialized flight
     *          behaviors requiring direct rate authority.
     * 
     * @warning Raw rate and throttle control - no position or altitude hold.
     *          Vehicle behavior is entirely dependent on control commands.
     * @note Throttle range: 0.0 = minimum, 1.0 = maximum motor output
     */
    bool set_target_rate_and_throttle(float roll_rate_dps, float pitch_rate_dps, float yaw_rate_dps, float throttle) override;

    /**
     * @brief Register a custom flight mode with scripting system
     * 
     * @param number Custom mode number identifier (user-defined)
     * @param full_name Full descriptive name for the custom mode
     * @param short_name Short abbreviation for display purposes
     * @return Pointer to custom mode state structure, nullptr if registration failed
     * 
     * @details Enables Lua scripts to register custom flight modes that extend
     *          vehicle functionality beyond built-in modes. Custom modes receive
     *          control authority and can implement specialized flight behaviors
     *          through the scripting interface.
     * 
     * Registration requirements:
     * - Unique mode number not conflicting with built-in modes
     * - Valid name strings (non-null, reasonable length)
     * - Available custom mode slots (limited to 5 total)
     * - Scripting system must be enabled and initialized
     * 
     * @warning Custom modes receive full vehicle control authority. Ensure
     *          safe flight behavior and proper error handling in mode scripts.
     * 
     * @note Custom modes integrate with standard mode switching mechanisms
     * @see ModeGuidedCustom for custom mode implementation framework
     * 
     * Source: ArduCopter custom mode registration in mode management system
     */
    AP_Vehicle::custom_mode_state* register_custom_mode(const uint8_t number, const char* full_name, const char* short_name) override;
#endif
#if MODE_CIRCLE_ENABLED
    /**
     * @brief Get current circle mode radius
     * 
     * @param[out] radius_m Current circle radius in meters
     * @return true if valid radius retrieved, false otherwise
     * 
     * @details Retrieves the current radius setting for circle flight mode.
     *          Circle mode flies the vehicle in a circular pattern around a
     *          center point at the specified radius.
     * 
     * @note Only available when MODE_CIRCLE_ENABLED is defined at compile time
     * @see ModeCircle for circle flight mode implementation
     */
    bool get_circle_radius(float &radius_m) override;
    
    /**
     * @brief Set circle mode rotation rate
     * 
     * @param rate_dps Circle rotation rate in degrees per second
     * @return true if rate was accepted, false otherwise
     * 
     * @details Sets the angular velocity for circle flight mode. Positive
     *          values rotate clockwise, negative values counterclockwise.
     *          Rate is limited by maximum centripetal acceleration limits.
     * 
     * @warning High rotation rates may exceed vehicle performance limits
     *          and cause loss of position control in circle mode.
     * 
     * @note Rate limits are enforced based on radius and vehicle capabilities
     * @see ModeCircle for circle flight mode implementation
     */
    bool set_circle_rate(float rate_dps) override;
#endif
    /**
     * @brief Set desired flight speed for autonomous modes
     * 
     * @param speed Desired flight speed in meters per second
     * @return true if speed was accepted, false otherwise
     * 
     * @details Sets the target flight speed for autonomous navigation modes
     *          including Auto, Guided, RTL, and SmartRTL. Speed affects
     *          waypoint navigation, return-to-launch operations, and guided
     *          mode positioning commands.
     * 
     * Speed validation includes:
     * - Minimum speed limits to maintain control authority
     * - Maximum speed limits based on vehicle configuration
     * - Flight mode compatibility checks
     * - Safety margin enforcement for obstacle avoidance
     * 
     * @warning Excessive speeds may compromise navigation accuracy and
     *          safety margins for obstacle avoidance systems.
     * 
     * @note Speed setting persists across flight mode changes where applicable
     * @see AC_WPNav for waypoint navigation speed control implementation
     */
    bool set_desired_speed(float speed) override;
#if MODE_AUTO_ENABLED
    /**
     * @brief Enable scripting-controlled navigation in Auto mode
     * 
     * @param mode Navigation scripting mode configuration
     * @return true if scripting navigation was enabled, false otherwise
     * 
     * @details Enables Lua scripts to take control of vehicle navigation during
     *          Auto mode mission execution. Scripts can implement custom navigation
     *          behaviors while integrating with the standard mission framework.
     * 
     * @warning Script navigation bypasses standard waypoint navigation. Ensure
     *          scripts implement safe navigation and collision avoidance.
     * 
     * @note Only available when MODE_AUTO_ENABLED is compiled in
     * @see nav_script_time() for navigation script execution interface
     */
    bool nav_scripting_enable(uint8_t mode) override;
    
    /**
     * @brief Get navigation script timing and command information
     * 
     * @param[out] id Script command identifier for tracking
     * @param[out] cmd Navigation command type for script execution
     * @param[out] arg1 First command argument (context-dependent)
     * @param[out] arg2 Second command argument (context-dependent)
     * @param[out] arg3 Third command argument (context-dependent)
     * @param[out] arg4 Fourth command argument (context-dependent)
     * @return true if script timing data is available, false otherwise
     * 
     * @details Retrieves navigation script execution parameters and timing
     *          information for the currently active script command. Used by
     *          mission scripting to coordinate navigation behaviors with
     *          mission timing requirements.
     * 
     * @note Arguments are context-dependent based on command type
     * @see nav_script_time_done() to signal command completion
     */
    bool nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4) override;
    
    /**
     * @brief Signal completion of navigation script command
     * 
     * @param id Script command identifier that was completed
     * 
     * @details Notifies the mission system that the specified navigation script
     *          command has completed execution. Enables mission progression to
     *          the next waypoint or command in the mission sequence.
     * 
     * @note ID must match the identifier provided by nav_script_time()
     */
    void nav_script_time_done(uint16_t id) override;
#endif
    /**
     * @brief Check Extended Kalman Filter failsafe status
     * 
     * @return true if EKF failsafe has been triggered, false otherwise
     * 
     * @details Provides access to EKF failsafe status for Lua scripts and
     *          external systems. EKF failsafe indicates navigation filter
     *          has detected significant inconsistencies or failures that
     *          compromise position and velocity estimation accuracy.
     * 
     * EKF failsafe triggers include:
     * - Excessive position or velocity variance indicating poor estimation
     * - Sensor inconsistencies between navigation sources (GPS, IMU, compass)
     * - Navigation innovation sequence failures indicating filter divergence
     * - Timeout conditions when navigation updates cease
     * 
     * @warning EKF failsafe indicates compromised navigation capability.
     *          Scripts should implement appropriate safety responses when
     *          this condition is detected.
     * 
     * @note This method is specifically provided for Lua script access
     * @see failsafe.ekf member variable for internal failsafe status
     * @see ekf_check() for detailed EKF health monitoring implementation
     * 
     * Source: ArduCopter/ekf_check.cpp - EKF monitoring and failsafe logic
     */
    bool has_ekf_failsafed() const override;
#endif // AP_SCRIPTING_ENABLED
    //--------------------------------------------------------------------------
    // VEHICLE STATE QUERY METHODS
    //--------------------------------------------------------------------------
    
    /**
     * @brief Check if vehicle is currently in landing phase
     * 
     * @return true if vehicle is landing, false otherwise
     * 
     * @details Determines whether the vehicle is currently executing a landing
     *          sequence or is in a flight mode where landing is the primary
     *          objective. Used by external systems and scripts to coordinate
     *          actions during landing operations.
     * 
     * Landing conditions include:
     * - Land flight mode active
     * - RTL mode in final landing phase
     * - Auto mode executing landing waypoint commands
     * - Emergency landing procedures active
     * 
     * @note Useful for payload release, landing gear deployment, or other
     *       landing-specific behaviors that need coordination with flight state
     * @see is_taking_off() for complementary takeoff state detection
     */
    bool is_landing() const override;
    
    /**
     * @brief Check if vehicle is currently in takeoff phase
     * 
     * @return true if vehicle is taking off, false otherwise
     * 
     * @details Determines whether the vehicle is currently executing a takeoff
     *          sequence or is in the initial climb phase after arming. Used
     *          for coordination of takeoff-specific behaviors and safety systems.
     * 
     * Takeoff conditions include:
     * - Auto mode executing takeoff commands
     * - Guided mode during autonomous takeoff
     * - Initial altitude gain after arming (within takeoff detection window)
     * - Climb phase before reaching navigation altitude
     * 
     * @note Useful for landing gear retraction, payload preparation, or other
     *       takeoff-specific behaviors requiring flight state coordination
     * @see is_landing() for complementary landing state detection
     */
    bool is_taking_off() const override;
    
    //--------------------------------------------------------------------------
    // CORE CONTROL LOOP METHODS
    //--------------------------------------------------------------------------
    
    /**
     * @brief RC input processing loop for pilot control interface
     * 
     * @details Processes RC receiver input data including stick positions,
     *          switch states, and auxiliary channel commands. Handles RC
     *          failsafe detection, input validation, and pilot command
     *          interpretation for manual and assisted flight modes.
     * 
     * RC processing includes:
     * - PWM signal decoding and validation
     * - Stick input scaling and dead zone processing
     * - Flight mode switch interpretation
     * - Auxiliary function switch processing
     * - RC failsafe monitoring and timeout detection
     * 
     * @note Called at 50Hz rate for responsive pilot input processing
     * @see read_radio() for low-level RC input acquisition
     * @see set_throttle_and_failsafe() for throttle processing and safety
     * 
     * Source: ArduCopter/radio.cpp - RC input processing implementation
     */
    void rc_loop();
    
    /**
     * @brief Throttle processing and motor output coordination
     * 
     * @details Processes pilot throttle input and coordinates with attitude
     *          and position controllers to generate appropriate motor commands.
     *          Handles throttle scaling, hover throttle learning, and integration
     *          with autonomous flight mode throttle management.
     * 
     * Throttle processing includes:
     * - Pilot throttle input interpretation and scaling
     * - Hover throttle estimation and learning
     * - Integration with altitude and position control systems
     * - Motor output coordination and mixing
     * - Throttle failsafe processing and validation
     * 
     * @note Integrates with attitude control for coordinated flight control
     * @see get_pilot_desired_climb_rate() for climb rate calculation
     * @see update_throttle_hover() for hover throttle learning
     */
    void throttle_loop();
    
    /**
     * @brief Battery and compass monitoring integration
     * 
     * @details Coordinates battery monitoring with compass health checking
     *          to ensure both power management and navigation accuracy.
     *          Integrates multiple sensor health checks into unified
     *          vehicle health assessment.
     * 
     * Combined monitoring includes:
     * - Battery voltage, current, and capacity tracking
     * - Compass health and magnetic field validation
     * - Cross-system health correlation and validation
     * - Integrated failsafe coordination between power and navigation
     * 
     * @note Called at 10Hz rate for adequate health monitoring without
     *       excessive computational overhead
     * @see battery member for detailed power monitoring
     * @see compass health checking in sensor management
     */
    void update_batt_compass(void);
    
    //--------------------------------------------------------------------------
    // LOGGING SYSTEM METHODS
    //--------------------------------------------------------------------------
    
    /**
     * @brief High-rate control loop performance logging
     * 
     * @details Logs control loop execution timing and performance metrics
     *          for analysis of real-time system performance. Critical for
     *          tuning and debugging control system behavior.
     * 
     * @note Called at fast loop rate to capture timing variations
     * @see loop_rate_logging() for rate-specific performance tracking
     */
    void loop_rate_logging();
    
    /**
     * @brief Medium-rate system status and telemetry logging
     * 
     * @details Logs comprehensive system status information including sensor
     *          health, navigation state, flight mode status, and performance
     *          metrics at 10Hz rate for detailed flight analysis.
     * 
     * @note Balanced logging rate providing detailed information without
     *       excessive storage consumption or processing overhead
     */
    void ten_hz_logging_loop();
    
    /**
     * @brief High-frequency navigation and control state logging
     * 
     * @details Logs navigation filter outputs, control loop performance,
     *          and attitude data at 25Hz for detailed flight dynamics
     *          analysis and control system tuning.
     * 
     * @note Higher rate captures control system dynamics while managing
     *       storage and processing requirements efficiently
     */
    void twentyfive_hz_logging();
    
    /**
     * @brief Low-rate housekeeping and maintenance tasks
     * 
     * @details Executes non-critical housekeeping tasks that can tolerate
     *          lower update rates including parameter validation, system
     *          health checks, and maintenance operations.
     * 
     * @note 3Hz rate provides adequate responsiveness for non-critical
     *       functions while conserving processing resources
     */
    void three_hz_loop();
    
    /**
     * @brief Very low-rate system maintenance and statistics
     * 
     * @details Handles system maintenance tasks requiring minimal update
     *          frequency including performance statistics, long-term health
     *          monitoring, and periodic maintenance operations.
     * 
     * @note 1Hz rate is sufficient for long-term monitoring and maintenance
     *       tasks that don't require rapid response times
     */
    void one_hz_loop();
    //--------------------------------------------------------------------------
    // FLIGHT MODE SUPPORT METHODS
    //--------------------------------------------------------------------------
    
    /**
     * @brief Initialize simple mode bearing reference
     * 
     * @details Initializes the bearing reference used by Simple and Super Simple
     *          flight modes to provide pilot-relative control regardless of
     *          vehicle orientation. Simple mode allows pilots to maintain
     *          intuitive control when the vehicle's heading changes.
     * 
     * Simple mode operation:
     * - Forward stick always moves vehicle away from pilot
     * - Backward stick always moves vehicle toward pilot  
     * - Left/right stick moves vehicle left/right relative to pilot
     * - Control reference is independent of vehicle yaw angle
     * 
     * @note Called during arming sequence and when entering simple mode
     * @see update_simple_mode() for ongoing simple mode calculations
     * @see update_super_simple_bearing() for advanced simple mode behavior
     * 
     * Source: Simple mode bearing initialization in flight mode setup
     */
    void init_simple_bearing();
    
    /**
     * @brief Update simple mode control transformations
     * 
     * @details Updates the coordinate transformations required for Simple mode
     *          operation, converting pilot stick inputs from simple mode
     *          reference frame to vehicle body frame for control processing.
     * 
     * Simple mode transformations include:
     * - Pilot input coordinate rotation based on simple bearing
     * - Stick input scaling and transformation to vehicle reference
     * - Simple mode status validation and reference updates
     * - Integration with normal flight control processing
     * 
     * @note Called continuously during simple mode operation
     * @see init_simple_bearing() for simple mode initialization
     * @see simple_cos_yaw and simple_sin_yaw for transformation coefficients
     */
    void update_simple_mode(void);
    
    /**
     * @brief Update Super Simple mode bearing reference
     * 
     * @param force_update Force immediate bearing update regardless of conditions
     * 
     * @details Updates the bearing reference for Super Simple mode, which
     *          automatically adjusts the simple mode reference based on
     *          vehicle position relative to home. Super Simple mode provides
     *          intuitive control even when the vehicle travels far from the
     *          original arming location.
     * 
     * Super Simple mode behavior:
     * - Bearing reference updates when vehicle moves >20m from home
     * - Forward stick always moves vehicle away from home position
     * - Backward stick always moves vehicle toward home position
     * - Automatic reference adjustment for improved pilot orientation
     * 
     * @warning Super Simple mode requires valid GPS position and home location
     * @note Only updates when conditions warrant bearing reference change
     * @see init_simple_bearing() for initial bearing setup
     * @see update_simple_mode() for coordinate transformations
     */
    void update_super_simple_bearing(bool force_update);
    
    //--------------------------------------------------------------------------
    // SENSOR DATA PROCESSING METHODS
    //--------------------------------------------------------------------------
    
    /**
     * @brief Read and process AHRS (Attitude Heading Reference System) data
     * 
     * @details Retrieves current attitude, heading, and navigation data from
     *          the AHRS system including Extended Kalman Filter outputs.
     *          Critical for flight control, navigation, and vehicle state
     *          estimation throughout the control system.
     * 
     * AHRS data processing includes:
     * - Attitude estimates (roll, pitch, yaw) from IMU fusion
     * - Position and velocity estimates from multi-sensor navigation
     * - Heading reference with magnetic declination compensation
     * - Navigation filter health and accuracy assessment
     * - Integration with flight control and navigation systems
     * 
     * @note Called at main loop rate for real-time attitude and navigation data
     * @see AP_AHRS for attitude and heading reference system implementation
     * @see ekf_check() for navigation filter health monitoring
     * 
     * Source: ArduCopter AHRS integration and navigation data processing
     */
    void read_AHRS(void);
    
    /**
     * @brief Update altitude estimation and control references
     * 
     * @details Processes altitude data from multiple sources including
     *          barometer, GPS, and rangefinder to provide accurate altitude
     *          estimates for flight control and navigation systems.
     * 
     * Altitude processing includes:
     * - Barometric altitude with temperature and pressure compensation
     * - GPS altitude integration and validation
     * - Rangefinder terrain-relative altitude for low-altitude operations
     * - Multi-source altitude fusion and error detection
     * - Altitude reference frame management (MSL, AGL, relative to home)
     * 
     * Altitude references:
     * - Barometric altitude relative to home position
     * - GPS altitude above mean sea level (MSL)
     * - Rangefinder altitude above ground level (AGL)
     * - Terrain-following altitude with terrain database integration
     * 
     * @note Critical for altitude hold, terrain following, and landing operations
     * @see baro_alt member for barometric altitude storage
     * @see rangefinder integration for terrain-relative operations
     * 
     * Source: ArduCopter altitude estimation and sensor fusion algorithms
     */
    void update_altitude();
    //--------------------------------------------------------------------------
    // NAVIGATION QUERY METHODS
    //--------------------------------------------------------------------------
    
    /**
     * @brief Get distance to current waypoint target
     * 
     * @param[out] distance Distance to current waypoint in meters
     * @return true if valid waypoint distance available, false otherwise
     * 
     * @details Retrieves the current horizontal distance from vehicle position
     *          to the active waypoint target. Used for navigation monitoring,
     *          arrival detection, and external system coordination.
     * 
     * @note Returns false if no active waypoint or navigation system unavailable
     * @see get_wp_bearing_deg() for bearing to waypoint
     * @see AC_WPNav for waypoint navigation implementation
     * 
     * Source: Navigation system waypoint distance calculation
     */
    bool get_wp_distance_m(float &distance) const override;
    
    /**
     * @brief Get bearing to current waypoint target
     * 
     * @param[out] bearing Bearing to current waypoint in degrees
     * @return true if valid waypoint bearing available, false otherwise
     * 
     * @details Retrieves the current bearing from vehicle position to the
     *          active waypoint target. Bearing is measured clockwise from
     *          North (0°) for navigation reference and display purposes.
     * 
     * @note Returns false if no active waypoint or navigation system unavailable
     * @see get_wp_distance_m() for distance to waypoint
     * @see AC_WPNav for waypoint navigation implementation
     */
    bool get_wp_bearing_deg(float &bearing) const override;
    
    /**
     * @brief Get cross-track error for current waypoint navigation
     * 
     * @param[out] xtrack_error Cross-track error in meters (lateral deviation)
     * @return true if valid cross-track error available, false otherwise
     * 
     * @details Retrieves the cross-track error representing lateral deviation
     *          from the intended flight path between waypoints. Positive values
     *          indicate deviation to the right of the intended track, negative
     *          values indicate deviation to the left.
     * 
     * Cross-track error applications:
     * - Navigation performance monitoring and analysis
     * - Path following accuracy assessment
     * - Wind drift compensation evaluation
     * - Navigation algorithm tuning and optimization
     * 
     * @note Returns false if no active navigation path or insufficient data
     * @see AC_WPNav for cross-track error calculation methodology
     * 
     * Source: Waypoint navigation cross-track calculation algorithms
     */\n    bool get_wp_crosstrack_error_m(float &xtrack_error) const override;
    
    /**
     * @brief Get current rate controller targets in earth frame
     * 
     * @param[out] rate_ef_targets Rate targets in earth frame (rad/s)
     * @return true if valid rate targets available, false otherwise
     * 
     * @details Retrieves the current angular rate targets from the attitude
     *          control system expressed in earth reference frame. Used for
     *          control system monitoring, analysis, and external system
     *          coordination requiring rate reference information.
     * 
     * Rate target components (earth frame):
     * - X-axis: Roll rate target (rad/s)
     * - Y-axis: Pitch rate target (rad/s)  
     * - Z-axis: Yaw rate target (rad/s)
     * 
     * @note Earth frame rates are independent of vehicle attitude changes
     * @see AC_AttitudeControl for attitude and rate control implementation
     * @see run_rate_controller_main() for high-frequency rate control loop
     * 
     * Source: Attitude control system rate target calculation
     */
    bool get_rate_ef_targets(Vector3f& rate_ef_targets) const override;

    //--------------------------------------------------------------------------
    // ATTITUDE CONTROL METHODS (Source: ArduCopter/Attitude.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Update learned hover throttle value
     * 
     * @details Continuously learns and updates the throttle setting required
     *          to maintain hover flight. The learned hover throttle is used
     *          for altitude control, takeoff/landing operations, and provides
     *          a baseline for throttle control in various flight modes.
     * 
     * Hover throttle learning includes:
     * - Analysis of throttle required to maintain altitude during stable hover
     * - Weight and balance compensation for varying vehicle configurations
     * - Environmental factor compensation (air density, temperature)
     * - Long-term learning with outlier rejection for accuracy
     * - Integration with altitude and position control systems
     * 
     * @note Learning occurs during stable hover conditions with minimal
     *       altitude or velocity changes to ensure accurate calibration
     * @see get_pilot_desired_climb_rate() for altitude control integration
     * @see pos_control system for hover throttle utilization
     * 
     * Source: ArduCopter/Attitude.cpp - Hover throttle learning algorithm
     */
    void update_throttle_hover();
    
    /**
     * @brief Calculate pilot desired climb rate from throttle input
     * 
     * @return Desired climb rate in m/s (positive = climb, negative = descent)
     * 
     * @details Converts pilot throttle stick input to desired climb rate for
     *          altitude control modes. Provides smooth and intuitive altitude
     *          control with appropriate scaling and dead zones for precise
     *          altitude management.
     * 
     * Climb rate calculation features:
     * - Throttle stick scaling with configurable sensitivity
     * - Center stick dead zone for stable hover
     * - Maximum climb/descent rate limiting for safety
     * - Exponential response curves for improved pilot feel
     * - Integration with altitude hold and position control modes
     * 
     * @note Returns 0.0 when throttle stick is in center dead zone for hover
     * @see update_throttle_hover() for hover throttle baseline learning
     * @see AC_PosControl for altitude control implementation
     */
    float get_pilot_desired_climb_rate();
    
    /**
     * @brief Get throttle setting for non-takeoff operations
     * 
     * @return Throttle value for normal flight operations
     * 
     * @details Provides appropriate throttle setting for flight operations
     *          that are not in takeoff phase. Used to ensure smooth transitions
     *          between takeoff and normal flight modes while maintaining
     *          proper control authority and vehicle stability.
     * 
     * @note Different from hover throttle as it accounts for flight mode
     *       specific requirements and operational context
     * @see update_throttle_hover() for learned hover baseline
     */
    float get_non_takeoff_throttle();
    
    /**
     * @brief Set altitude control integrator from pilot throttle
     * 
     * @details Initializes the altitude control system's integral term based
     *          on current pilot throttle input. Used during transitions from
     *          manual throttle control to automatic altitude control to
     *          provide smooth transitions without sudden altitude changes.
     * 
     * Integrator initialization includes:
     * - Current pilot throttle as integrator baseline
     * - Smooth transition prevention for altitude control engagement
     * - Mode change bumpless transfer for improved flight characteristics
     * - Integration with position control system initialization
     * 
     * @note Critical for smooth transitions when entering altitude control modes
     * @see AC_PosControl for altitude control integrator management
     */
    void set_accel_throttle_I_from_pilot_throttle();
    
    /**
     * @brief Rotate body frame coordinates to North-East frame
     * 
     * @param[in,out] x X-coordinate input (body frame), output (North-East frame)
     * @param[in,out] y Y-coordinate input (body frame), output (North-East frame)
     * 
     * @details Transforms coordinates from vehicle body reference frame to
     *          North-East earth reference frame using current vehicle heading.
     *          Essential for navigation calculations, waypoint following,
     *          and position control operations.
     * 
     * Coordinate transformation:
     * - Body X-axis (forward) -> North-East coordinates
     * - Body Y-axis (right) -> North-East coordinates  
     * - Rotation based on current vehicle yaw angle
     * - Preserves vector magnitude during rotation
     * 
     * @note Used extensively in navigation and position control calculations
     * @see Simple mode transformations for pilot input coordinate rotation
     */
    void rotate_body_frame_to_NE(float &x, float &y);
    
    /**
     * @brief Get pilot commanded descent speed
     * 
     * @return Pilot desired descent speed in appropriate units
     * 
     * @details Interprets pilot input to determine desired descent speed
     *          for controlled descent operations including landing sequences,
     *          altitude reductions, and emergency descent procedures.
     * 
     * @note Used for landing operations and controlled descent modes
     * @see get_pilot_desired_climb_rate() for general climb rate calculation
     */
    uint16_t get_pilot_speed_dn() const;
    
    /**
     * @brief Execute main rate controller at high frequency
     * 
     * @details Runs the primary attitude rate controller at maximum frequency
     *          for precise attitude control and vehicle stability. This is the
     *          innermost control loop providing direct motor command generation
     *          based on attitude rate errors and control system demands.
     * 
     * Rate controller functions:
     * - Angular rate error calculation (desired vs actual rates)
     * - PID control loop execution for all three axes
     * - Motor mixing and command generation
     * - Control output limiting and saturation handling
     * - High-frequency execution (400Hz to 8kHz depending on configuration)
     * 
     * @warning This is a time-critical function requiring deterministic execution
     *          timing for stable flight control. Any blocking operations or
     *          excessive processing can cause loss of vehicle control.
     * 
     * @note Called at fastest loop rate for maximum control responsiveness
     * @see rate_controller_thread() for rate controller thread implementation
     * @see AC_AttitudeControl for attitude control system implementation
     * 
     * Source: ArduCopter/Attitude.cpp - High-frequency rate control loop
     */
    void run_rate_controller_main();

    //--------------------------------------------------------------------------
    // HIGH-FREQUENCY RATE CONTROLLER METHODS
    // (Conditional compilation: AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Rate controller execution rates configuration
     * 
     * @details Structure defining execution rates for different components
     *          of the high-frequency rate controller system. Enables optimal
     *          performance tuning based on hardware capabilities and flight
     *          requirements.
     * 
     * Rate configuration components:
     * - fast_logging_rate: High-frequency logging for detailed analysis
     * - medium_logging_rate: Medium-frequency logging for general monitoring  
     * - filter_rate: Digital filter update frequency
     * - main_loop_rate: Primary control loop execution rate
     */
    struct RateControllerRates {
        uint8_t fast_logging_rate;      ///< High-frequency logging rate divider
        uint8_t medium_logging_rate;    ///< Medium-frequency logging rate divider
        uint8_t filter_rate;            ///< Digital filter update rate divider
        uint8_t main_loop_rate;         ///< Main control loop rate divider
    };

    /**
     * @brief Calculate optimal gyroscope decimation factor
     * 
     * @param gyro_decimation Current gyroscope decimation setting
     * @param rate_hz Target rate in Hz for gyroscope processing
     * @return Calculated decimation factor for optimal performance
     * 
     * @details Calculates the appropriate gyroscope sample decimation to achieve
     *          the desired processing rate while maximizing data utilization
     *          and minimizing computational overhead.
     */
    uint8_t calc_gyro_decimation(uint8_t gyro_decimation, uint16_t rate_hz);
    
    /**
     * @brief High-frequency rate controller thread execution
     * 
     * @details Executes the rate controller in a dedicated high-priority thread
     *          for maximum timing precision and minimal jitter. Critical for
     *          achieving stable flight control at frequencies up to 8kHz.
     * 
     * @warning Thread execution must maintain strict timing requirements.
     *          Any blocking operations can cause loss of vehicle control.
     */
    void rate_controller_thread();
    
    /**
     * @brief Update digital filters in rate controller
     * 
     * @details Updates digital filters used in the rate control loop including
     *          low-pass filters, notch filters, and dynamic filtering systems
     *          for optimal control performance and noise rejection.
     */
    void rate_controller_filter_update();
    
    /**
     * @brief Update high-frequency rate controller logging
     * 
     * @details Manages high-rate logging of rate controller performance data
     *          for detailed analysis and tuning of control system behavior.
     *          Balances data collection with computational efficiency.
     */
    void rate_controller_log_update();
    
    /**
     * @brief Configure rate controller execution rates
     * 
     * @param rate_decimation Rate decimation factor for processing
     * @param rates Rate configuration structure to update
     * @param warn_cpu_high Flag indicating high CPU utilization warning
     * 
     * @details Configures the execution rates for various rate controller
     *          components based on hardware capabilities and performance
     *          requirements. Adapts rates when CPU utilization is high.
     */
    void rate_controller_set_rates(uint8_t rate_decimation, RateControllerRates& rates, bool warn_cpu_high);
    
    /**
     * @brief Enable high-frequency rate control loop
     * 
     * @param rate_decimation Decimation factor for rate processing
     * @param rates Rate configuration for fast loop operation
     * 
     * @details Enables high-frequency rate controller operation for improved
     *          control performance when hardware capabilities support it.
     */
    void enable_fast_rate_loop(uint8_t rate_decimation, RateControllerRates& rates);
    
    /**
     * @brief Disable high-frequency rate control loop
     * 
     * @param rates Rate configuration to revert to standard operation
     * 
     * @details Disables high-frequency rate controller and reverts to standard
     *          rate operation when performance requirements cannot be met or
     *          hardware limitations are encountered.
     */
    void disable_fast_rate_loop(RateControllerRates& rates);
    
    /**
     * @brief Update dynamic notch filter at specified rate
     * 
     * @details Updates dynamic notch filters in the main control loop to
     *          automatically reject vibration and resonance frequencies
     *          that could compromise control system performance.
     * 
     * @note Dynamic notch filters adapt to changing vehicle characteristics
     *       and operational conditions for optimal performance
     */
    void update_dynamic_notch_at_specified_rate_main();

#if AC_CUSTOMCONTROL_MULTI_ENABLED
    void run_custom_controller() { custom_control.update(); }
#endif

    // avoidance.cpp
    void low_alt_avoidance();

#if HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED
    // avoidance_adsb.cpp
    void avoidance_adsb_update(void);
#endif  // HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED

    // baro_ground_effect.cpp
    void update_ground_effect_detector(void);
    void update_ekf_terrain_height_stable();

    // commands.cpp
    void update_home_from_EKF();
    void set_home_to_current_location_inflight();
    bool set_home_to_current_location(bool lock) override WARN_IF_UNUSED;
    bool set_home(const Location& loc, bool lock) override WARN_IF_UNUSED;

    // compassmot.cpp
    MAV_RESULT mavlink_compassmot(const GCS_MAVLINK &gcs_chan);

    // crash_check.cpp
    void crash_check();
    void thrust_loss_check();
    void yaw_imbalance_check();
    LowPassFilterFloat yaw_I_filt{0.05f};
    uint32_t last_yaw_warn_ms;
    void parachute_check();
    void parachute_release();
    void parachute_manual_release();

    // ekf_check.cpp
    void ekf_check();
    bool ekf_over_threshold();
    void failsafe_ekf_event();
    void failsafe_ekf_off_event(void);
    void failsafe_ekf_recheck();
    void check_ekf_reset();
    void check_vibration();

    // esc_calibration.cpp
    void esc_calibration_startup_check();
    void esc_calibration_passthrough();
    void esc_calibration_auto();
    void esc_calibration_notify();
    void esc_calibration_setup();

    // events.cpp
    bool failsafe_option(FailsafeOption opt) const;
    void failsafe_radio_on_event();
    void failsafe_radio_off_event();
    void handle_battery_failsafe(const char* type_str, const int8_t action);
    void failsafe_gcs_check();
    void failsafe_gcs_on_event(void);
    void failsafe_gcs_off_event(void);
    void failsafe_terrain_check();
    void failsafe_terrain_set_status(bool data_ok);
    void failsafe_terrain_on_event();
    void gpsglitch_check();
    void failsafe_deadreckon_check();
    void set_mode_RTL_or_land_with_pause(ModeReason reason);
    void set_mode_SmartRTL_or_RTL(ModeReason reason);
    void set_mode_SmartRTL_or_land_with_pause(ModeReason reason);
    void set_mode_auto_do_land_start_or_RTL(ModeReason reason);
    void set_mode_brake_or_land_with_pause(ModeReason reason);
    bool should_disarm_on_failsafe();
    void do_failsafe_action(FailsafeAction action, ModeReason reason);
    void announce_failsafe(const char *type, const char *action_undertaken=nullptr);

    // failsafe.cpp
    void failsafe_enable();
    void failsafe_disable();
#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    void afs_fs_check(void);
#endif

    // fence.cpp
#if AP_FENCE_ENABLED
    void fence_check();
    void fence_checks_async() override;
#endif

    // heli.cpp
    void heli_init();
    void check_dynamic_flight(void);
    bool should_use_landing_swash() const;
    void update_heli_control_dynamics(void);
    void heli_update_landing_swash();
    float get_pilot_desired_rotor_speed() const;
    void heli_update_rotor_speed_targets();
    void heli_update_autorotation();
    void update_collective_low_flag(int16_t throttle_control);

    // inertia.cpp
    void read_inertia();

    // landing_detector.cpp
    void update_land_and_crash_detectors();
    void update_land_detector();
    void set_land_complete(bool b);
    void set_land_complete_maybe(bool b);
    void update_throttle_mix();
    bool get_force_flying() const;
#if HAL_LOGGING_ENABLED
    enum class LandDetectorLoggingFlag : uint16_t {
        LANDED               = 1U <<  0,
        LANDED_MAYBE         = 1U <<  1,
        LANDING              = 1U <<  2,
        STANDBY_ACTIVE       = 1U <<  3,
        WOW                  = 1U <<  4,
        RANGEFINDER_BELOW_2M = 1U <<  5,
        DESCENT_RATE_LOW     = 1U <<  6,
        ACCEL_STATIONARY     = 1U <<  7,
        LARGE_ANGLE_ERROR    = 1U <<  8,
        LARGE_ANGLE_REQUEST  = 1U <<  8,
        MOTOR_AT_LOWER_LIMIT = 1U <<  9,
        THROTTLE_MIX_AT_MIN  = 1U << 10,
    };
    struct {
        uint32_t last_logged_ms;
        uint32_t last_logged_count;
        uint16_t last_logged_flags;
    } land_detector;
    void Log_LDET(uint16_t logging_flags, uint32_t land_detector_count);
#endif

#if AP_LANDINGGEAR_ENABLED
    // landing_gear.cpp
    void landinggear_update();
#endif

    // standby.cpp
    void standby_update();

#if HAL_LOGGING_ENABLED
    // methods for AP_Vehicle:
    const AP_Int32 &get_log_bitmask() override { return g.log_bitmask; }
    const struct LogStructure *get_log_structures() const override {
        return log_structure;
    }
    uint8_t get_num_log_structures() const override;

    // Log.cpp
    void Log_Write_Control_Tuning();
    void Log_Write_Attitude();
    void Log_Write_Rate();
    void Log_Write_EKF_POS();
    void Log_Write_PIDS();
    void Log_Write_Data(LogDataID id, int32_t value);
    void Log_Write_Data(LogDataID id, uint32_t value);
    void Log_Write_Data(LogDataID id, int16_t value);
    void Log_Write_Data(LogDataID id, uint16_t value);
    void Log_Write_Data(LogDataID id, float value);
    void Log_Write_Parameter_Tuning(uint8_t param, float tuning_val, float tune_min, float tune_max);
    void Log_Video_Stabilisation();
    void Log_Write_Guided_Position_Target(ModeGuided::SubMode submode, const Vector3f& pos_target, bool terrain_alt, const Vector3f& vel_target, const Vector3f& accel_target);
    void Log_Write_Guided_Attitude_Target(ModeGuided::SubMode target_type, float roll, float pitch, float yaw, const Vector3f &ang_vel, float thrust, float climb_rate);
    void Log_Write_SysID_Setup(uint8_t systemID_axis, float waveform_magnitude, float frequency_start, float frequency_stop, float time_fade_in, float time_const_freq, float time_record, float time_fade_out);
    void Log_Write_SysID_Data(float waveform_time, float waveform_sample, float waveform_freq, float angle_x, float angle_y, float angle_z, float accel_x, float accel_y, float accel_z);
    void Log_Write_Vehicle_Startup_Messages();
    void Log_Write_Rate_Thread_Dt(float dt, float dtAvg, float dtMax, float dtMin);
#endif  // HAL_LOGGING_ENABLED

    //--------------------------------------------------------------------------
    // FLIGHT MODE MANAGEMENT METHODS (Source: ArduCopter/mode.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Set flight mode with specified reason
     * 
     * @param mode Flight mode to activate (using Mode::Number enumeration)
     * @param reason Reason for mode change (for logging and analysis)
     * @return true if mode change was successful, false otherwise
     * 
     * @details Attempts to change the vehicle to the specified flight mode
     *          with comprehensive validation and safety checks. Mode changes
     *          are validated against current vehicle state, sensor availability,
     *          and safety requirements before activation.
     * 
     * Mode change validation includes:
     * - Pre-flight safety checks (for modes requiring arming)
     * - Sensor availability validation (GPS for position modes, etc.)
     * - Vehicle state compatibility assessment
     * - Mode-specific prerequisite verification
     * - Smooth transition preparation and execution
     * 
     * @note Mode change reasons are logged for flight analysis and debugging
     * @see mode_change_failed() for handling failed mode transitions
     * @see ModeReason enumeration for available reason codes
     * 
     * Source: ArduCopter/mode.cpp - Flight mode management and validation
     */
    bool set_mode(Mode::Number mode, ModeReason reason);
    
    /**
     * @brief Set flight mode using numeric identifier (AP_Vehicle override)
     * 
     * @param new_mode Numeric flight mode identifier
     * @param reason Reason for mode change
     * @return true if mode change was successful, false otherwise
     * 
     * @details Override of AP_Vehicle::set_mode() providing Copter-specific
     *          mode change handling. Converts numeric mode identifier to
     *          appropriate Mode::Number and performs full mode validation.
     * 
     * @note This override ensures Copter-specific mode validation while
     *       maintaining compatibility with base AP_Vehicle interface
     * @see set_mode(Mode::Number, ModeReason) for detailed mode change logic
     */
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override;
    
    /// Last reason for mode change (for logging and analysis)
    ModeReason _last_reason;
    
    /**
     * @brief Handle failed flight mode change attempts
     * 
     * @param mode Pointer to mode that failed to activate
     * @param reason Human-readable explanation for failure
     * 
     * @details Called when a flight mode change attempt fails, providing
     *          comprehensive error handling including logging, user notification,
     *          and appropriate fallback actions to maintain vehicle safety.
     * 
     * Failed mode change handling:
     * - Error logging with detailed failure reason
     * - Ground control station notification
     * - Audio/visual warning generation
     * - Fallback mode selection if appropriate
     * - Safety system activation if required
     * 
     * @note Ensures pilots are immediately informed of mode change failures
     *       which could indicate system problems or operational constraints
     * @see set_mode() for mode change validation logic
     */
    void mode_change_failed(const Mode *mode, const char *reason);
    
    /**
     * @brief Get current flight mode number
     * 
     * @return Current flight mode as numeric identifier
     * 
     * @details Returns the numeric identifier for the currently active flight
     *          mode. Used for telemetry reporting, mode display, and external
     *          system integration requiring mode status information.
     * 
     * @note Override of AP_Vehicle::get_mode() for base class compatibility
     * @see flightmode member for current mode object reference
     */
    uint8_t get_mode() const override { return (uint8_t)flightmode->mode_number(); }
    
    /**
     * @brief Check if current flight mode requires mission data
     * 
     * @return true if current mode needs valid mission, false otherwise
     * 
     * @details Determines if the currently active flight mode requires
     *          valid mission data to operate safely. Used for pre-flight
     *          validation and mission upload requirements.
     * 
     * Mission-dependent modes include:
     * - Auto mode (requires waypoint mission)
     * - RTL mode (requires home position)
     * - SmartRTL mode (requires return path data)
     * - Auto modes with mission-specific commands
     * 
     * @note Override of AP_Vehicle method for Copter-specific mode analysis
     * @see AP_Mission for mission data management
     */
    bool current_mode_requires_mission() const override;
    
    /**
     * @brief Update current flight mode processing
     * 
     * @details Executes the current flight mode's main update cycle including
     *          mode-specific control logic, navigation processing, and state
     *          management. Called at main loop rate to maintain responsive
     *          flight mode behavior.
     * 
     * Flight mode updates include:
     * - Mode-specific control algorithm execution
     * - Pilot input processing and interpretation
     * - Navigation and guidance system updates
     * - Mode state management and transitions
     * - Safety monitoring and constraint enforcement
     * 
     * @note Called at main loop rate (typically 400Hz) for responsive control
     * @see flightmode member for current mode object
     * @see Mode base class for flight mode implementation framework
     */
    void update_flight_mode();
    
    /**
     * @brief Send flight mode notifications
     * 
     * @details Sends current flight mode information to ground control stations,
     *          companion computers, and other external systems requiring mode
     *          status updates. Ensures all connected systems are aware of
     *          current vehicle mode and operational status.
     * 
     * Mode notifications include:
     * - MAVLink mode status messages
     * - Telemetry radio mode updates
     * - LED and audio indicator updates
     * - Companion computer status messages
     * - On-screen display (OSD) mode information
     * 
     * @note Called when mode changes occur and periodically for status updates
     * @see GCS_MAVLink for ground control station communication
     */
    void notify_flight_mode();

    /**
     * @brief Check if flight mode can be activated from ground control station
     * 
     * @param mode_num Flight mode number to check for GCS availability
     * @return true if mode can be activated via GCS, false otherwise
     * 
     * @details Determines if the specified flight mode can be activated
     *          remotely through ground control station commands. Some modes
     *          may be restricted to RC transmitter activation for safety
     *          or operational reasons.
     * 
     * GCS mode restrictions may apply to:
     * - Manual control modes requiring immediate pilot override capability
     * - Test modes that should only be activated with direct pilot control
     * - Emergency modes reserved for RC transmitter activation
     * - Modes requiring specific safety acknowledgments
     * 
     * @note Mode availability through GCS may depend on current vehicle
     *       state, arming status, and safety configuration
     * @see set_mode() for mode activation with safety validation
     */
    bool gcs_mode_enabled(const Mode::Number mode_num);

    //--------------------------------------------------------------------------
    // LANDING MODE METHODS (Source: ArduCopter/mode_land.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Activate landing mode with optional pause sequence
     * 
     * @param reason Reason for landing mode activation (for logging and analysis)
     * 
     * @details Initiates landing mode with an optional pause sequence that allows
     *          the vehicle to stabilize before beginning descent. The pause provides
     *          time for pilot intervention if the landing location is unsuitable
     *          and helps ensure stable landing approach conditions.
     * 
     * Landing sequence with pause:
     * 1. **Transition Phase**: Switch to landing mode with position hold
     * 2. **Pause Phase**: Brief hover period for stability and pilot assessment
     * 3. **Descent Phase**: Controlled descent to landing surface
     * 4. **Ground Contact**: Landing detection and motor disarm
     * 
     * Landing mode features:
     * - Automatic descent rate control based on altitude and conditions
     * - Landing site assessment using rangefinder and terrain data
     * - Pilot override capability throughout landing sequence
     * - Integration with precision landing system when available
     * - Battery failsafe compatibility for emergency landings
     * 
     * @note Pause duration configurable via LAND_PAUSE parameter
     * @warning Landing mode will descend to ground level - ensure safe landing area
     * @see landing_with_GPS() for GPS-assisted landing capability assessment
     * @see ModeLand class for complete landing mode implementation
     * 
     * Source: ArduCopter/mode_land.cpp - Landing mode implementation and control
     */
    void set_mode_land_with_pause(ModeReason reason);
    
    /**
     * @brief Check if GPS-assisted landing is available
     * 
     * @return true if GPS-assisted landing available, false if using alternative methods
     * 
     * @details Determines if the current landing operation can utilize GPS
     *          position information for enhanced landing accuracy and safety.
     *          GPS-assisted landing provides improved position hold during
     *          descent and enables precision landing capabilities.
     * 
     * GPS landing assessment includes:
     * - GPS fix quality and accuracy validation
     * - EKF position estimate reliability check
     * - Landing site coordinate availability
     * - Precision landing system integration status
     * - Alternative sensor availability (optical flow, rangefinder)
     * 
     * GPS landing benefits:
     * - Stable position hold during descent phase
     * - Wind drift compensation during landing
     * - Precision landing integration for automated systems
     * - Landing site coordinate logging for analysis
     * - Integration with return-to-launch (RTL) operations
     * 
     * Alternative landing methods (when GPS unavailable):
     * - Visual inertial odometry for position estimation
     * - Optical flow sensor for drift compensation
     * - Dead reckoning with IMU-only navigation
     * - Manual pilot control with attitude stabilization
     * 
     * @note GPS availability affects landing precision and safety margins
     * @see position_ok() for overall position estimate validation
     * @see AC_PrecLand for precision landing system integration
     * 
     * Source: Landing mode GPS integration and capability assessment
     */
    bool landing_with_GPS();

    //--------------------------------------------------------------------------
    // MOTOR TEST METHODS (Source: ArduCopter/motor_test.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Execute motor test output sequence
     * 
     * @details Generates motor test output signals based on current test
     *          configuration and parameters. Used during motor testing
     *          procedures to verify individual motor operation, wiring,
     *          and control response for vehicle setup and troubleshooting.
     * 
     * Motor test output includes:
     * - Individual motor control for isolated testing
     * - Sequential motor testing for systematic verification
     * - Configurable throttle levels for different test scenarios
     * - Safety monitoring and automatic shutoff capabilities
     * - Integration with motor output safety systems
     * 
     * @warning SAFETY CRITICAL: Motor test can cause unexpected vehicle movement.
     *          Propellers must be removed or vehicle secured before testing.
     *          Personnel should maintain safe distance during test procedures.
     * 
     * @note Only active when motor test mode is enabled and safety conditions met
     * @see mavlink_motor_test_start() for test initiation procedures
     * @see motor_test_stop() for immediate test termination
     * 
     * Source: ArduCopter/motor_test.cpp - Motor testing and verification system
     */
    void motor_test_output();
    
    /**
     * @brief Validate motor control permissions and safety conditions
     * 
     * @param gcs_chan MAVLink GCS channel requesting motor control
     * @param check_rc Flag indicating whether to verify RC transmitter status
     * @param mode Human-readable string describing the requested mode
     * @return true if motor control is permitted, false otherwise
     * 
     * @details Performs comprehensive safety validation before allowing motor
     *          control operations including motor testing, calibration, and
     *          direct motor commands. Ensures safe conditions exist and
     *          proper authorization is in place before motor activation.
     * 
     * Safety validation includes:
     * - Vehicle disarmed state verification (motors must be stopped)
     * - RC transmitter connection status (if check_rc enabled)
     * - Ground control station authorization validation
     * - Safety switch and interlock status assessment
     * - Battery voltage and system health verification
     * - Pilot acknowledgment requirements for dangerous operations
     * 
     * Authorization requirements:
     * - Valid GCS connection with appropriate permissions
     * - Safety acknowledgment from operator
     * - Vehicle in safe state (disarmed, stable, on ground)
     * - Emergency stop capability (RC transmitter or GCS)
     * 
     * @warning Motor control bypass normal safety systems. Use extreme caution.
     * @note Different validation levels for different motor control modes
     * @see mavlink_motor_test_start() for motor test authorization flow
     */\n    bool mavlink_motor_control_check(const GCS_MAVLINK &gcs_chan, bool check_rc, const char* mode);
    
    /**
     * @brief Start MAVLink-controlled motor test sequence
     * 
     * @param gcs_chan MAVLink GCS channel requesting motor test
     * @param motor_seq Motor sequence/number to test
     * @param throttle_type Type of throttle control (PWM, percentage, etc.)
     * @param throttle_value Throttle value for motor test
     * @param timeout_sec Maximum test duration in seconds
     * @param motor_count Number of motors to test in sequence
     * @return MAV_RESULT indicating success/failure of test initiation
     * 
     * @details Initiates a controlled motor test sequence through MAVLink
     *          commands, allowing ground control stations and test equipment
     *          to systematically verify motor operation and vehicle setup.
     * 
     * Motor test parameters:
     * - **motor_seq**: Specific motor number or test sequence identifier
     * - **throttle_type**: Control method (PWM microseconds, percentage, etc.)
     * - **throttle_value**: Test throttle level within safe operating range
     * - **timeout_sec**: Automatic shutoff time for safety (max duration)
     * - **motor_count**: Number of motors in sequential test procedure
     * 
     * Test sequence types:
     * - Individual motor testing for specific motor validation
     * - Sequential testing for complete vehicle motor verification
     * - Timed testing with automatic shutoff for safety
     * - Variable throttle testing for response characterization
     * 
     * Safety features:
     * - Automatic timeout to prevent runaway conditions
     * - Emergency stop capability via RC transmitter or GCS
     * - Throttle limiting to prevent dangerous power levels
     * - Continuous safety monitoring during test execution
     * - Immediate shutoff on safety violation detection
     * 
     * @warning EXTREME CAUTION: Motor test with propellers installed can cause
     *          serious injury or death. Remove propellers or secure vehicle.
     * 
     * @note Returns MAV_RESULT status codes per MAVLink specification
     * @see motor_test_output() for test execution implementation
     * @see motor_test_stop() for immediate test termination
     * @see mavlink_motor_control_check() for pre-test safety validation
     * 
     * Source: MAVLink motor test protocol implementation and safety systems
     */
    MAV_RESULT mavlink_motor_test_start(const GCS_MAVLINK &gcs_chan, uint8_t motor_seq, uint8_t throttle_type, float throttle_value, float timeout_sec, uint8_t motor_count);
    
    /**
     * @brief Immediately stop all motor test operations
     * 
     * @details Provides immediate emergency stop functionality for motor test
     *          operations, terminating all motor output and returning vehicle
     *          to safe state. Can be called at any time during motor testing
     *          for immediate safety response.
     * 
     * Emergency stop actions:
     * - Immediate cessation of all motor test outputs
     * - Motor output return to safe/off state
     * - Test mode flag clearing and state reset
     * - Safety system re-engagement
     * - Status notification to ground control station
     * 
     * @note Does not require safety checks - always executes immediately
     * @see mavlink_motor_test_start() for test initiation procedures
     * @see motor_test_output() for test execution system
     * 
     * Source: Emergency stop system for motor testing operations
     */
    void motor_test_stop();

    //--------------------------------------------------------------------------
    // MOTOR CONTROL METHODS (Source: ArduCopter/motors.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Check conditions for automatic vehicle disarming
     * 
     * @details Monitors vehicle state and environmental conditions to determine
     *          if automatic disarming should occur. Automatic disarming provides
     *          safety by shutting down motors when the vehicle has been idle
     *          or has completed landing operations.
     * 
     * Auto-disarm conditions include:
     * - Vehicle has been on ground for configured duration
     * - Throttle stick has been at minimum for specified time
     * - No pilot input or movement detected for timeout period
     * - Landing detection confirms vehicle is safely on ground
     * - Battery voltage below critical threshold (emergency disarm)
     * - System errors requiring immediate motor shutdown
     * 
     * Auto-disarm safety features:
     * - Configurable delay prevents accidental disarming during brief stops
     * - Landing detector integration ensures safe ground contact
     * - Pilot input monitoring allows override of auto-disarm sequence
     * - Emergency disarm capability for critical system failures
     * - Status notification to pilot and ground control systems
     * 
     * @note Auto-disarm timing configurable via DISARM_DELAY parameter
     * @see set_land_complete() for landing detection integration
     * @see arming system for comprehensive arming/disarming management
     * 
     * Source: ArduCopter/motors.cpp - Motor control and safety systems
     */
    void auto_disarm_check();
    
    /**
     * @brief Generate motor output commands with configurable authority
     * 
     * @param full_push Enable full motor output authority when true
     * 
     * @details Coordinates motor output generation from all control systems
     *          including attitude control, position control, and manual pilot
     *          inputs. Applies safety limits, motor mixing, and output scaling
     *          to produce final motor commands for vehicle control.
     * 
     * Motor output processing includes:
     * - Control system command integration (attitude, position, manual)
     * - Motor mixing for frame-specific configurations
     * - Output limiting and saturation handling
     * - Safety interlock and emergency stop integration
     * - Motor test and calibration mode support
     * - Throttle curve and hover point compensation
     * 
     * Full push operation:
     * - **full_push=true**: Normal operation with complete control authority
     * - **full_push=false**: Limited authority for testing or emergency modes
     * 
     * Safety integrations:
     * - Motor interlock switch monitoring
     * - Emergency stop and failsafe override capability
     * - Arming state validation before motor activation
     * - Battery failsafe and low voltage protection
     * - Control system health monitoring and degraded mode operation
     * 
     * @note Called at main loop rate for responsive motor control
     * @see motors_output_main() for high-frequency motor output processing
     * @see run_rate_controller_main() for attitude control integration
     * 
     * Source: Motor output coordination and safety system integration
     */
    void motors_output(bool full_push = true);
    
    /**
     * @brief Main motor output processing at highest frequency
     * 
     * @details Executes the primary motor output processing loop at maximum
     *          frequency for optimal control response and vehicle stability.
     *          This function performs the final motor command generation,
     *          mixing, and safety validation before sending commands to ESCs.
     * 
     * High-frequency motor processing includes:
     * - Final motor mixing from attitude control demands
     * - Real-time safety limit enforcement and saturation handling
     * - Motor command smoothing and filtering for clean output
     * - ESC protocol formatting (PWM, DShot, OneShot, etc.)
     * - Motor failure detection and compensation algorithms
     * - Emergency stop and safety interlock immediate response
     * 
     * Performance considerations:
     * - Executes at fastest possible rate (400Hz to 8kHz)
     * - Minimal computational overhead for deterministic timing
     * - Direct hardware interface for minimum latency
     * - Real-time priority for stable flight control
     * 
     * @warning TIME CRITICAL: Any processing delays can cause control
     *          instability and potential loss of vehicle control.
     * 
     * @note Separate from motors_output() to enable different execution rates
     * @see motors_output() for comprehensive motor output coordination
     * @see AP_Motors library for frame-specific motor mixing implementations
     * 
     * Source: High-frequency motor output processing and ESC communication
     */
    void motors_output_main();
    
    /**
     * @brief Monitor for lost vehicle conditions and responses
     * 
     * @details Detects conditions indicating the vehicle may be lost or
     *          experiencing severe control problems, triggering appropriate
     *          recovery actions and notifications. Helps prevent flyaways
     *          and enables recovery of vehicles in distress.
     * 
     * Lost vehicle detection includes:
     * - Extended periods without pilot input or control response
     * - Vehicle position estimates indicating uncontrolled flight
     * - Communication loss combined with unexpected vehicle behavior
     * - Battery depletion beyond safe return capability
     * - Navigation system failures preventing controlled flight
     * - Sensor failures compromising vehicle controllability
     * 
     * Recovery actions include:
     * - Emergency return-to-launch (RTL) activation
     * - Emergency landing procedure initiation
     * - Maximum range failsafe activation
     * - Audio/visual beacon activation for vehicle location
     * - Emergency frequency transmission for search and rescue
     * - Last known position logging for recovery operations
     * 
     * @note Works in conjunction with failsafe systems for comprehensive safety
     * @see failsafe_check() for integrated safety system monitoring
     * @see set_mode_RTL_or_land_with_pause() for emergency mode activation
     * 
     * Source: Vehicle recovery and lost vehicle detection algorithms
     */
    void lost_vehicle_check();

    //--------------------------------------------------------------------------
    // NAVIGATION METHODS (Source: ArduCopter/navigation.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Execute navigation system updates
     * 
     * @details Runs comprehensive navigation system updates including waypoint
     *          navigation, position control, obstacle avoidance, and navigation
     *          filter processing. Central coordination point for all navigation
     *          subsystems ensuring coordinated vehicle movement and path following.
     * 
     * Navigation update functions:
     * - Waypoint navigation progress and path following
     * - Position and velocity control loop updates
     * - Obstacle avoidance and path planning integration
     * - Navigation filter and state estimation updates
     * - Cross-track error calculation and correction
     * - Navigation mode-specific processing and coordination
     * 
     * @note Called at navigation loop rate (typically 50-100Hz) for smooth
     *       navigation performance with adequate response to environmental changes
     * @see AC_WPNav for waypoint navigation implementation
     * @see AC_PosControl for position control system
     * @see AC_Avoid for obstacle avoidance integration
     * 
     * Source: ArduCopter/navigation.cpp - Navigation system coordination
     */
    void run_nav_updates(void);
    
    /**
     * @brief Calculate bearing from current position to home
     * 
     * @return Bearing to home position in centidegrees (0-35999)
     * 
     * @details Calculates the compass bearing from current vehicle position
     *          to the home (launch) position. Used for return-to-launch
     *          operations, pilot orientation reference, and navigation
     *          display information.
     * 
     * Bearing calculation includes:
     * - Great circle calculation accounting for Earth curvature
     * - Magnetic declination compensation for compass accuracy
     * - Wraparound handling for bearing continuity (0-360°)
     * - GPS position validation and error handling
     * 
     * @note Returns cached value if GPS position is invalid or home not set
     * @see home_distance() for complementary distance calculation
     * @see _home_bearing private member for cached bearing storage
     * 
     * Source: Navigation system home bearing calculation algorithms
     */
    int32_t home_bearing();
    
    /**
     * @brief Calculate distance from current position to home
     * 
     * @return Distance to home position in centimeters
     * 
     * @details Calculates the horizontal distance from current vehicle position
     *          to the home (launch) position. Used for return-to-launch
     *          operations, range monitoring, and navigation safety checks.
     * 
     * Distance calculation includes:
     * - Great circle distance calculation for accuracy over long distances
     * - GPS position validation and error handling
     * - Distance caching for computational efficiency
     * - Integration with failsafe systems for range monitoring
     * 
     * @note Returns cached value if GPS position is invalid or home not set
     * @see home_bearing() for complementary bearing calculation
     * @see _home_distance private member for cached distance storage
     * 
     * Source: Navigation system home distance calculation algorithms
     */
    uint32_t home_distance();

    //--------------------------------------------------------------------------
    // PARAMETER MANAGEMENT METHODS (Source: ArduCopter/Parameters.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Load and initialize all vehicle parameters
     * 
     * @details Loads complete parameter set from persistent storage (EEPROM)
     *          and performs parameter validation, conversion, and initialization.
     *          This is a critical system initialization function that must
     *          complete successfully before vehicle operation can begin.
     * 
     * Parameter loading includes:
     * - EEPROM parameter retrieval with corruption detection
     * - Parameter schema validation and version compatibility
     * - Default value assignment for missing or invalid parameters
     * - Parameter range validation and constraint enforcement
     * - Legacy parameter conversion for firmware upgrades
     * - Parameter group initialization and cross-validation
     * 
     * Parameter categories loaded:
     * - Vehicle configuration (frame type, motor layout, etc.)
     * - Control system tuning (PID gains, filter settings)
     * - Navigation and guidance parameters
     * - Safety system thresholds and behaviors
     * - Communication and telemetry settings
     * - Sensor calibration data and configurations
     * 
     * @note Override of AP_Vehicle::load_parameters() for Copter-specific setup
     * @warning System will not arm until parameter loading completes successfully
     * @see convert_pid_parameters() for PID parameter upgrade handling
     * @see AP_Param system for parameter storage and management
     * 
     * Source: ArduCopter/Parameters.cpp - Parameter system initialization
     */
    void load_parameters(void) override;
    
    /**
     * @brief Convert legacy PID parameters to current format
     * 
     * @details Converts PID controller parameters from older firmware versions
     *          to current parameter schema format. Ensures parameter continuity
     *          during firmware upgrades while maintaining flight characteristics
     *          and avoiding need for complete re-tuning.
     * 
     * PID parameter conversion includes:
     * - Legacy attitude controller PID parameter migration
     * - Position controller PID parameter format updates
     * - Parameter scaling and unit conversions
     * - Default value assignment for new PID parameters
     * - Validation of converted parameter ranges and relationships
     * 
     * Converted PID systems:
     * - Attitude control (roll, pitch, yaw rate controllers)
     * - Position control (horizontal and vertical position PIDs)
     * - Velocity control (velocity tracking PID controllers)
     * - Navigation control (waypoint following PIDs)
     * 
     * @note Called during parameter loading to ensure compatibility
     * @see load_parameters() for overall parameter initialization
     * @see AC_AttitudeControl and AC_PosControl for PID implementations
     */
    void convert_pid_parameters(void);
    
#if HAL_PROXIMITY_ENABLED
    /**
     * @brief Convert proximity sensor parameters (conditional compilation)
     * 
     * @details Converts proximity sensor parameters from legacy formats
     *          to current schema when proximity sensor support is enabled.
     *          Maintains sensor configuration and obstacle avoidance settings
     *          across firmware upgrades.
     * 
     * Proximity parameter conversion includes:
     * - Sensor type and configuration parameter migration
     * - Obstacle avoidance threshold and behavior updates
     * - Sensor mounting and orientation parameter conversion
     * - Range and accuracy parameter format updates
     * 
     * @note Only compiled when HAL_PROXIMITY_ENABLED is defined
     * @see AP_Proximity library for proximity sensor implementation
     */
    void convert_prx_parameters();
#endif
    
    /**
     * @brief Convert landing gear parameters to current format
     * 
     * @details Converts landing gear control parameters from legacy formats
     *          to current parameter schema. Maintains landing gear behavior
     *          and configuration across firmware versions for vehicles
     *          equipped with retractable landing gear systems.
     * 
     * Landing gear parameter conversion includes:
     * - Deployment and retraction timing parameter updates
     * - Servo control parameter format migration
     * - Automatic deployment logic parameter conversion
     * - Safety interlock parameter schema updates
     * 
     * @note Conversion applies to vehicles with landing gear systems
     * @see AP_LandingGear library for landing gear control implementation
     */
    void convert_lgr_parameters(void);

    // precision_landing.cpp
    void init_precland();
    void update_precland();

    //--------------------------------------------------------------------------
    // RADIO CONTROL METHODS (Source: ArduCopter/radio.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Initialize default RC input dead zones
     * 
     * @details Sets up default dead zone values for RC input channels to
     *          provide stable center positions and prevent control jitter
     *          from small stick movements. Dead zones are essential for
     *          stable hover and precise control in all flight modes.
     * 
     * Default dead zone configuration:
     * - Throttle channel: Configurable dead zone for altitude hold modes
     * - Roll/pitch channels: Small dead zones for stable attitude control
     * - Yaw channel: Dead zone to prevent unwanted rotation
     * - Auxiliary channels: Mode-specific dead zones for switches and knobs
     * 
     * @note Dead zones can be customized via RC channel parameters
     * @see init_rc_in() for comprehensive RC input initialization
     * @see RC_Channel library for detailed RC input processing
     */
    void default_dead_zones();
    
    /**
     * @brief Initialize RC input system and channel assignments
     * 
     * @details Configures RC receiver interface and establishes channel
     *          assignments for primary flight controls and auxiliary functions.
     *          Validates RC system configuration and ensures proper signal
     *          reception before enabling pilot control inputs.
     * 
     * RC input initialization includes:
     * - RC receiver protocol detection and configuration
     * - Primary control channel assignment (roll, pitch, throttle, yaw)
     * - Auxiliary channel assignment for flight modes and functions
     * - RC range calibration and validation
     * - Failsafe pulse width configuration and testing
     * - Dead zone initialization for stable control
     * 
     * Supported RC protocols:
     * - PPM (Pulse Position Modulation) for legacy receivers
     * - SBUS (Serial Bus) protocol for FrSky and compatible systems
     * - DSM/DSMX for Spektrum and compatible receivers
     * - CRSF (Crossfire) for long-range control systems
     * - SRXL for Multiplex and compatible receivers
     * 
     * @warning RC system must be properly configured before flight operations
     * @note RC input validation is part of pre-arm safety checks
     * @see init_rc_out() for RC output initialization
     * @see read_radio() for ongoing RC input processing
     * 
     * Source: RC input system initialization and protocol configuration
     */
    void init_rc_in();
    
    /**
     * @brief Initialize RC output system for servo and motor control
     * 
     * @details Configures RC output channels for motor control, servo operation,
     *          and auxiliary device control. Establishes output protocols,
     *          frequency settings, and safety configurations for reliable
     *          vehicle control and system operation.
     * 
     * RC output initialization includes:
     * - Motor output channel assignment and configuration
     * - Servo output setup for control surfaces and auxiliary devices
     * - Output protocol selection (PWM, DShot, OneShot, etc.)
     * - Output frequency configuration for different device types
     * - Safety state configuration for failsafe conditions
     * - Output range and limit configuration for proper device operation
     * 
     * Supported output protocols:
     * - PWM (Pulse Width Modulation) for traditional ESCs and servos
     * - DShot for digital ESC communication with telemetry feedback
     * - OneShot125/OneShot42 for high-frequency ESC control
     * - Multishot for ultra-high-frequency racing applications
     * - Serial protocols for advanced ESC integration
     * 
     * @note Output configuration must match connected hardware requirements
     * @see init_rc_in() for RC input initialization
     * @see motors_output() for motor control output generation
     * 
     * Source: RC output system initialization and protocol configuration
     */
    void init_rc_out();
    
    /**
     * @brief Read and process RC receiver input data
     * 
     * @details Reads current RC receiver data, performs input validation,
     *          and updates control channel values for flight control processing.
     *          Handles RC failsafe detection and provides pilot input data
     *          to all flight control systems.
     * 
     * RC data processing includes:
     * - Raw RC pulse width reading from receiver interface
     * - Input validation and range checking for signal integrity
     * - Dead zone application and stick centering
     * - Control channel scaling and calibration
     * - Auxiliary channel processing for switches and analog inputs
     * - RC failsafe detection and timeout monitoring
     * - Input filtering for smooth control response
     * 
     * RC failsafe monitoring:
     * - Signal loss detection through pulse timing analysis
     * - Receiver RSSI (signal strength) monitoring where available
     * - Failsafe pulse detection for controlled signal loss
     * - Communication timeout detection for complete signal loss
     * 
     * @note Called at main loop rate for responsive pilot control
     * @see set_throttle_and_failsafe() for throttle processing with failsafe
     * @see RC_Channel library for detailed channel processing
     * 
     * Source: RC receiver data processing and failsafe monitoring
     */
    void read_radio();
    
    /**
     * @brief Process throttle input with integrated failsafe monitoring
     * 
     * @param throttle_pwm Raw throttle pulse width from RC receiver
     * 
     * @details Processes throttle channel input while simultaneously monitoring
     *          for RC failsafe conditions. Combines throttle control processing
     *          with safety system integration for reliable pilot control and
     *          automatic failsafe response when communication is lost.
     * 
     * Throttle processing includes:
     * - Raw PWM conversion to throttle control values
     * - Throttle range scaling and calibration
     * - Dead zone application for stable hover control
     * - Throttle curve application for improved pilot feel
     * - Integration with altitude control systems
     * 
     * Failsafe integration:
     * - RC signal quality assessment based on throttle channel
     * - Failsafe threshold comparison for automatic triggering
     * - Failsafe counter management for delayed activation
     * - Integration with comprehensive failsafe system
     * 
     * @note Throttle channel often used as primary failsafe indicator
     * @see read_radio() for complete RC input processing
     * @see failsafe_check() for comprehensive safety monitoring
     * 
     * Source: Throttle control processing with integrated failsafe detection
     */
    void set_throttle_and_failsafe(uint16_t throttle_pwm);
    
    /**
     * @brief Update throttle zero detection flag
     * 
     * @param throttle_control Current throttle control value
     * 
     * @details Updates the throttle zero flag based on current throttle
     *          control input, providing information about pilot intent
     *          for motor shutdown. Used by safety systems to determine
     *          when pilot intends to shut down motors or stop vehicle.
     * 
     * Throttle zero detection:
     * - Debounced throttle position analysis to prevent false triggers
     * - Integration with motor interlock system for safety
     * - Pilot intent assessment for automatic disarming logic
     * - Safety system input for emergency shutdown procedures
     * 
     * @note Used by auto-disarm logic and safety systems
     * @see throttle_zero flag in ap structure for current state
     * @see auto_disarm_check() for automatic disarming logic
     */
    void set_throttle_zero_flag(int16_t throttle_control);
    
    /**
     * @brief Enable direct RC passthrough to motor outputs
     * 
     * @details Bypasses normal flight control processing and directly
     *          passes RC input signals to motor outputs. Used for ESC
     *          calibration, motor testing, and manual control scenarios
     *          where flight control processing is not desired.
     * 
     * Passthrough operation:
     * - Direct RC signal routing to motor output channels
     * - Bypass of attitude control and flight control systems
     * - Raw pilot input transmission to motors for direct control
     * - Safety monitoring maintained during passthrough operation
     * 
     * Typical applications:
     * - ESC calibration procedures requiring full throttle range
     * - Motor testing and configuration validation
     * - Manual control during system development and testing
     * - Emergency manual control when flight systems are compromised
     * 
     * @warning EXTREME CAUTION: Bypasses flight control safety systems.
     *          Only use in controlled environments with proper safety precautions.
     * 
     * @note Safety interlocks remain active even in passthrough mode
     * @see motor_test_output() for controlled motor testing procedures
     * 
     * Source: Direct RC input to motor output passthrough system
     */
    void radio_passthrough_to_motors();
    
    /**
     * @brief Get middle throttle position for control scaling
     * 
     * @return Middle throttle position in appropriate control units
     * 
     * @details Returns the configured middle throttle position used for
     *          control scaling and throttle curve calculations. Middle
     *          throttle represents the neutral position for altitude
     *          control modes and provides reference for throttle scaling.
     * 
     * Middle throttle applications:
     * - Altitude control mode throttle scaling reference
     * - Throttle curve calculation and pilot input interpretation
     * - Control system gain scheduling based on throttle position
     * - Pilot input scaling for different flight mode requirements
     * 
     * @note Configurable via RC throttle channel parameters
     * @see get_pilot_desired_climb_rate() for altitude control integration
     * @see RC_Channel configuration for throttle channel setup
     */
    int16_t get_throttle_mid(void);

    //--------------------------------------------------------------------------
    // SENSOR PROCESSING METHODS (Source: ArduCopter/sensors.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Read and process barometric pressure sensor data
     * 
     * @details Reads barometric pressure data and converts it to altitude
     *          information for flight control and navigation systems.
     *          Barometric altitude provides stable altitude reference
     *          independent of GPS availability and is critical for
     *          altitude control in all flight modes.
     * 
     * Barometer processing includes:
     * - Raw pressure data acquisition from barometric sensors
     * - Temperature compensation for accurate pressure readings
     * - Altitude calculation using standard atmospheric model
     * - Altitude filtering and noise reduction for stable control
     * - Home altitude reference establishment and maintenance
     * - Integration with EKF for multi-sensor altitude fusion
     * 
     * Barometric altitude applications:
     * - Primary altitude reference for altitude control modes
     * - Backup altitude source when GPS altitude is unavailable
     * - Relative altitude measurement from takeoff/arming location
     * - Terrain following altitude reference in conjunction with rangefinder
     * - Landing detection through altitude rate and consistency analysis
     * 
     * @note Barometric altitude affected by weather changes and requires
     *       periodic calibration for absolute accuracy
     * @see update_altitude() for comprehensive altitude estimation
     * @see baro_alt member for processed barometric altitude storage
     * 
     * Source: Barometric pressure sensor processing and altitude calculation
     */
    void read_barometer(void);
    
    /**
     * @brief Initialize rangefinder sensors for terrain sensing
     * 
     * @details Initializes rangefinder sensors for distance measurement
     *          to ground or obstacles. Rangefinders provide accurate
     *          terrain-relative altitude measurement essential for
     *          low-altitude operations, landing detection, and terrain following.
     * 
     * Rangefinder initialization includes:
     * - Sensor type detection and configuration
     * - Communication interface setup (I2C, UART, PWM, etc.)
     * - Sensor mounting orientation and offset configuration
     * - Range limits and accuracy parameter setup
     * - Health monitoring and error detection initialization
     * - Integration with terrain following and obstacle avoidance systems
     * 
     * Supported rangefinder types:
     * - Ultrasonic sensors (MaxBotix, HC-SR04, etc.)
     * - Laser rangefinders (LiDAR-Lite, TerraRanger, etc.)
     * - Time-of-flight sensors for precision distance measurement
     * - Radar altimeters for all-weather operation
     * - Camera-based range estimation systems
     * 
     * @note Multiple rangefinder support for redundancy and coverage
     * @see read_rangefinder() for ongoing rangefinder data processing
     * @see rangefinder_state member for sensor configuration storage
     * 
     * Source: Rangefinder sensor initialization and configuration
     */
    void init_rangefinder(void);
    
    /**
     * @brief Read and process rangefinder sensor data
     * 
     * @details Reads distance measurements from rangefinder sensors and
     *          processes the data for terrain sensing, obstacle detection,
     *          and altitude control applications. Provides accurate
     *          ground-relative distance measurements for precision operations.
     * 
     * Rangefinder processing includes:
     * - Raw distance measurement acquisition from sensors
     * - Data validation and outlier detection for reliable measurements
     * - Sensor health monitoring and error detection
     * - Distance filtering and smoothing for stable control input
     * - Terrain offset calculation for navigation reference
     * - Integration with EKF for enhanced position estimation
     * 
     * Measurement applications:
     * - Terrain-relative altitude control for low-altitude operations
     * - Landing detection through ground proximity sensing
     * - Obstacle avoidance distance measurement
     * - Precision landing guidance and approach control
     * - Surface tracking for agricultural and inspection applications
     * - Automatic takeoff height validation and safety monitoring
     * 
     * Data quality validation:
     * - Range limit validation (minimum and maximum sensor range)
     * - Signal quality assessment for measurement reliability
     * - Multi-sensor comparison for consistency verification
     * - Environmental condition compensation (temperature, humidity)
     * 
     * @note Rangefinder accuracy varies with surface type and environmental conditions
     * @see rangefinder_alt_ok() for measurement validity assessment
     * @see update_rangefinder_terrain_offset() for terrain reference integration
     * 
     * Source: Rangefinder sensor data processing and validation algorithms
     */
    void read_rangefinder(void);
    
    /**
     * @brief Validate rangefinder altitude measurement quality
     * 
     * @return true if rangefinder altitude is reliable for control, false otherwise
     * 
     * @details Assesses the quality and reliability of rangefinder altitude
     *          measurements to determine if they can be safely used for
     *          altitude control and terrain-relative operations.
     * 
     * Rangefinder validation includes:
     * - Measurement within valid sensor range limits
     * - Signal quality and consistency assessment
     * - Sensor health and communication status verification
     * - Measurement stability and noise level analysis
     * - Environmental condition suitability evaluation
     * - Multi-sensor consistency checking where applicable
     * 
     * Quality criteria:
     * - Distance measurement within sensor specification range
     * - Consistent measurements over time without excessive noise
     * - Sensor communication active and error-free
     * - Surface conditions suitable for rangefinder technology
     * - Measurement updates at expected frequency
     * 
     * @note Used by altitude control and terrain following systems
     * @see rangefinder_up_ok() for upward-facing rangefinder validation
     * @see read_rangefinder() for rangefinder data processing
     * 
     * Source: Rangefinder measurement quality assessment algorithms
     */
    bool rangefinder_alt_ok() const;
    
    /**
     * @brief Validate upward-facing rangefinder measurement quality
     * 
     * @return true if upward rangefinder is reliable, false otherwise
     * 
     * @details Assesses the quality and reliability of upward-facing
     *          rangefinder measurements used for ceiling detection,
     *          indoor navigation, and obstacle avoidance in the vertical axis.
     * 
     * Upward rangefinder applications:
     * - Ceiling detection for indoor operations
     * - Vertical obstacle avoidance in confined spaces
     * - Bridge and overpass clearance detection
     * - Multi-level structure navigation
     * - Altitude limiting in enclosed environments
     * 
     * @note Separate validation from downward rangefinder due to different
     *       operational requirements and environmental conditions
     * @see rangefinder_alt_ok() for downward rangefinder validation
     * @see rangefinder_up_state member for upward rangefinder configuration
     */
    bool rangefinder_up_ok() const;
    
    /**
     * @brief Update terrain offset reference from rangefinder data
     * 
     * @details Updates the terrain altitude offset used for terrain-relative
     *          navigation and control operations. Combines rangefinder
     *          measurements with barometric and GPS altitude data to
     *          provide accurate terrain following capabilities.
     * 
     * Terrain offset processing includes:
     * - Rangefinder ground distance integration with barometric altitude
     * - Terrain height calculation for navigation reference
     * - Offset validation and consistency checking
     * - Terrain following reference update for flight modes
     * - Integration with terrain database when available
     * - Terrain slope estimation for improved navigation accuracy
     * 
     * Terrain following applications:
     * - Agricultural spraying operations at consistent height above crops
     * - Pipeline and powerline inspection at safe terrain clearance
     * - Mapping and survey operations with terrain-relative altitude
     * - Search and rescue operations following ground contours
     * - Precision landing approach with terrain awareness
     * 
     * @note Critical for terrain following flight modes and surface tracking
     * @see surface_tracking member for terrain following state management
     * @see AC_WPNav terrain following integration
     * 
     * Source: Terrain offset calculation and terrain following integration
     */
    void update_rangefinder_terrain_offset();
    
    /**
     * @brief Process optical flow sensor data for position estimation
     * 
     * @details Reads and processes optical flow sensor data to provide
     *          velocity and position estimates when GPS is unavailable.
     *          Optical flow enables position hold and limited autonomous
     *          flight in GPS-denied environments.
     * 
     * Optical flow processing includes:
     * - Raw optical flow data acquisition from sensor
     * - Flow vector conversion to velocity estimates
     * - Body frame to earth frame coordinate transformation
     * - Velocity scaling based on altitude and sensor characteristics
     * - Integration with EKF for position and velocity estimation
     * - Flow quality assessment and validation
     * 
     * Optical flow applications:
     * - Indoor position hold without GPS availability
     * - Position control in GPS-jammed or denied environments
     * - Precision positioning for close-proximity operations
     * - Velocity estimation backup when GPS velocity unavailable
     * - Landing approach guidance using ground texture
     * - Collision avoidance through optical flow divergence
     * 
     * Flow measurement requirements:
     * - Sufficient ground texture for optical tracking
     * - Appropriate altitude for sensor field of view
     * - Adequate lighting conditions for image processing
     * - Stable sensor mounting to prevent vibration effects
     * 
     * @note Optical flow accuracy depends on altitude, ground texture, and lighting
     * @see AP_OpticalFlow library for sensor implementation details
     * @see EKF integration for optical flow velocity fusion
     * 
     * Source: Optical flow sensor processing and velocity estimation
     */
    void update_optical_flow(void);

    //--------------------------------------------------------------------------
    // TAKEOFF VALIDATION METHODS (Source: ArduCopter/takeoff_check.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Perform takeoff readiness validation and safety checks
     * 
     * @details Validates vehicle readiness for takeoff operations including
     *          sensor health, environmental conditions, and safety prerequisites.
     *          Provides warnings and prevents takeoff when unsafe conditions
     *          are detected to ensure safe autonomous and manual takeoff operations.
     * 
     * Takeoff validation includes:
     * - GPS accuracy and satellite count verification for GPS-dependent modes
     * - EKF health and position estimate reliability assessment
     * - Battery voltage and capacity validation for flight operations
     * - Compass calibration and magnetic field interference checks
     * - Barometric pressure stability and altitude reference validation
     * - Accelerometer and gyroscope calibration verification
     * - RC transmitter signal quality and failsafe configuration
     * - Ground station communication link health assessment
     * 
     * Environmental safety checks:
     * - Wind speed assessment for safe takeoff conditions
     * - Geofence validation to ensure takeoff within permitted areas
     * - Obstacle detection using proximity sensors when available
     * - Runway or takeoff area clearance verification
     * - Weather conditions suitable for flight operations
     * 
     * Safety prerequisite validation:
     * - Pre-arm checks completion and all safety systems operational
     * - Flight mode appropriate for current mission and conditions
     * - Pilot readiness verification through control input assessment
     * - Emergency landing site availability and accessibility
     * - Communication link quality adequate for planned operation
     * 
     * Warning and notification system:
     * - Visual and audio warnings for detected safety issues
     * - Ground control station notification of takeoff status
     * - Pilot advisory messages for corrective actions required
     * - System status reporting for comprehensive safety assessment
     * 
     * @note Takeoff checks are more stringent than standard pre-arm checks
     * @warning Takeoff operations should not proceed until all checks pass
     * @see takeoff_check_warning_ms for warning timing management
     * @see Pre-arm check system for basic flight readiness validation
     * 
     * Source: ArduCopter/takeoff_check.cpp - Takeoff safety validation system
     */
    void takeoff_check();

    //--------------------------------------------------------------------------
    // SYSTEM INITIALIZATION AND STATUS METHODS (Source: ArduCopter/system.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Initialize ArduPilot system
     * 
     * @details Performs complete system initialization including hardware setup,
     *          sensor calibration, parameter loading, and subsystem initialization.
     *          This is the primary entry point for vehicle system startup and
     *          must complete successfully before flight operations can begin.
     * 
     * Initialization sequence includes:
     * - Hardware abstraction layer (HAL) initialization
     * - Parameter system loading and validation
     * - Sensor system initialization and calibration
     * - Flight control system setup and configuration
     * - Communication system initialization (MAVLink, telemetry)
     * - Safety system initialization and pre-arm checks
     * - Flight mode and navigation system setup
     * 
     * @note Override of AP_Vehicle::init_ardupilot() for Copter-specific setup
     * @warning System will not arm or allow flight until initialization completes
     * @see startup_INS_ground() for inertial sensor initialization
     * @see allocate_motors() for motor configuration setup
     * 
     * Source: ArduCopter/system.cpp - Complete system initialization sequence
     */
    void init_ardupilot() override;
    
    /**
     * @brief Initialize inertial navigation system on ground
     * 
     * @details Performs ground-based initialization of the inertial navigation
     *          system including IMU calibration, initial attitude determination,
     *          and navigation filter initialization. Critical for accurate
     *          flight control and navigation performance.
     * 
     * INS ground initialization includes:
     * - IMU sensor calibration and bias determination
     * - Initial attitude estimation from accelerometer data
     * - Gyroscope bias calibration during stationary period
     * - Compass calibration validation and integration
     * - Navigation filter initialization with ground reference
     * - Barometric pressure reference establishment
     * 
     * @warning Vehicle must remain stationary during INS initialization.
     *          Movement during calibration will compromise navigation accuracy.
     * 
     * @note Typically requires 10-30 seconds for complete initialization
     * @see init_ardupilot() for overall system initialization sequence
     * @see AP_InertialSensor for detailed IMU initialization
     */
    void startup_INS_ground();
    
    /**
     * @brief Check if vehicle position estimate is reliable
     * 
     * @return true if position estimate is acceptable for navigation, false otherwise
     * 
     * @details Validates the quality and reliability of the current position
     *          estimate from the Extended Kalman Filter. Used to determine
     *          if position-dependent flight modes and operations can be
     *          safely executed.
     * 
     * Position validation includes:
     * - EKF position estimate variance within acceptable limits
     * - GPS fix quality and satellite count validation
     * - Position estimate age and staleness checks
     * - Cross-validation between multiple position sources
     * - Navigation filter health and consistency verification
     * 
     * @note Required for GPS-dependent flight modes (Auto, Guided, RTL, etc.)
     * @see ekf_has_absolute_position() for absolute position availability
     * @see ekf_has_relative_position() for relative position capability
     * 
     * Source: Navigation system position validation algorithms
     */
    bool position_ok() const;
    
    /**
     * @brief Check if Extended Kalman Filter has absolute position reference
     * 
     * @return true if EKF has absolute position capability, false otherwise
     * 
     * @details Determines if the navigation filter has an absolute position
     *          reference (typically GPS) that enables global navigation
     *          operations. Absolute position allows waypoint navigation,
     *          return-to-launch, and coordinate-based flight operations.
     * 
     * @note Absolute position typically requires GPS fix with sufficient
     *       accuracy and satellite count for reliable navigation
     * @see position_ok() for overall position estimate validation
     * @see ekf_has_relative_position() for relative positioning capability
     */
    bool ekf_has_absolute_position() const;
    
    /**
     * @brief Check if Extended Kalman Filter has relative position capability
     * 
     * @return true if EKF can provide relative position, false otherwise
     * 
     * @details Determines if the navigation filter can provide relative
     *          position estimates suitable for position hold and limited
     *          navigation operations. Relative position may use optical flow,
     *          visual odometry, or dead reckoning when GPS is unavailable.
     * 
     * @note Relative position enables position hold and limited autonomous
     *       flight even without GPS availability
     * @see position_ok() for overall position validation
     * @see ekf_has_absolute_position() for absolute positioning capability
     */
    bool ekf_has_relative_position() const;
    
    /**
     * @brief Check if Extended Kalman Filter altitude estimate is reliable
     * 
     * @return true if EKF altitude is acceptable for altitude control, false otherwise
     * 
     * @details Validates the quality and reliability of altitude estimates
     *          from the Extended Kalman Filter. Used to determine if
     *          altitude-dependent operations and flight modes can be
     *          safely executed.
     * 
     * Altitude validation includes:
     * - Barometric altitude consistency and health
     * - GPS altitude validation and cross-reference
     * - Altitude estimate variance within acceptable limits
     * - Rangefinder integration and terrain following capability
     * 
     * @note Required for altitude hold and terrain following operations
     * @see update_altitude() for altitude estimation processing
     */
    bool ekf_alt_ok() const;
    
    /**
     * @brief Update automatic arming status
     * 
     * @details Updates the auto_armed flag which prevents automatic mission
     *          execution until pilot demonstrates readiness by raising throttle.
     *          Safety feature preventing unexpected vehicle movement during
     *          autonomous mission startup.
     * 
     * @note Auto missions will not begin until pilot raises throttle above
     *       minimum threshold, indicating readiness for flight operations
     * @see set_auto_armed() for auto-armed status control
     */
    void update_auto_armed();
    
    /**
     * @brief Check if data should be logged based on bitmask
     * 
     * @param mask Logging bitmask to check against current log settings
     * @return true if data should be logged, false otherwise
     * 
     * @details Determines if specific data categories should be logged based
     *          on the configured logging bitmask. Enables selective logging
     *          to manage storage consumption and system performance.
     * 
     * @note Logging decisions balance data collection needs with storage
     *       capacity and system performance requirements
     * @see g.log_bitmask for logging configuration parameter
     */
    bool should_log(uint32_t mask);
    
    /**
     * @brief Get vehicle frame configuration string
     * 
     * @return String description of current frame type (e.g., "QUAD", "HEXA", "TRI")
     * 
     * @details Returns a human-readable string describing the current vehicle
     *          frame configuration for display, logging, and diagnostic purposes.
     * 
     * @note Frame string reflects compile-time and parameter-based configuration
     * @see allocate_motors() for motor configuration based on frame type
     */
    const char* get_frame_string() const;
    
    /**
     * @brief Allocate and initialize motor configuration
     * 
     * @details Allocates and initializes the appropriate motor configuration
     *          based on vehicle frame type and configuration parameters.
     *          Sets up motor mixing, output assignments, and control algorithms
     *          specific to the vehicle configuration.
     * 
     * Motor allocation includes:
     * - Frame-specific motor mixing matrices
     * - Motor output channel assignments
     * - Hover throttle and control authority settings
     * - Safety and testing configuration
     * - Integration with attitude control systems
     * 
     * @note Must be called during system initialization before motor operations
     * @see MOTOR_CLASS macro for frame-specific motor class selection
     * @see motors member for allocated motor control object
     * 
     * Source: Vehicle frame-specific motor configuration and initialization
     */
    void allocate_motors(void);
    
    /**
     * @brief Check if vehicle is traditional helicopter configuration
     * 
     * @return true if vehicle is traditional helicopter, false otherwise
     * 
     * @details Determines if the current vehicle configuration is a traditional
     *          helicopter with collective pitch control and cyclic inputs.
     *          Used for helicopter-specific control algorithms and behaviors.
     * 
     * @note Traditional helicopters require specialized control algorithms
     *       different from multirotor configurations
     * @see FRAME_CONFIG macro for compile-time frame determination
     * @see heli_flags for helicopter-specific status information
     */
    bool is_tradheli() const;

    //--------------------------------------------------------------------------
    // TERRAIN HANDLING METHODS (Source: ArduCopter/terrain.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Update terrain database and terrain following systems
     * 
     * @details Updates terrain elevation data from various sources including
     *          SRTM database, rangefinder measurements, and real-time terrain
     *          mapping. Provides accurate terrain height information for
     *          terrain following flight modes and obstacle avoidance systems.
     * 
     * Terrain update processing includes:
     * - Terrain elevation database queries based on current position
     * - Real-time terrain height estimation using rangefinder data
     * - Terrain database caching for offline operation capability
     * - Terrain height interpolation for positions between database points
     * - Terrain slope calculation for flight path planning
     * - Integration with navigation systems for terrain-relative operations
     * 
     * Terrain data sources:
     * - SRTM (Shuttle Radar Topography Mission) global elevation database
     * - Rangefinder ground height measurements for local terrain mapping
     * - GPS altitude combined with barometric altitude for terrain estimation
     * - External terrain databases loaded via ground control station
     * - Real-time terrain mapping through sensor integration
     * 
     * Terrain following applications:
     * - Agricultural operations at consistent height above crops
     * - Pipeline and powerline inspection following terrain contours
     * - Search and rescue operations maintaining safe ground clearance
     * - Mapping missions with terrain-relative altitude control
     * - Landing approach with terrain awareness and obstacle avoidance
     * 
     * @note Terrain data accuracy depends on database resolution and currency
     * @warning Terrain following requires careful validation of terrain data quality
     * @see AP_Terrain library for terrain database management
     * @see update_rangefinder_terrain_offset() for real-time terrain sensing
     * 
     * Source: ArduCopter/terrain.cpp - Terrain database and following systems
     */
    void terrain_update();
    
    /**
     * @brief Log terrain-related data for analysis and debugging
     * 
     * @details Logs terrain height data, terrain following status, and
     *          terrain-relative navigation information for post-flight
     *          analysis and system debugging. Provides comprehensive
     *          terrain operation data for performance evaluation.
     * 
     * Terrain logging includes:
     * - Current terrain height estimates from database and sensors
     * - Terrain following mode status and target height information
     * - Terrain database lookup success/failure status
     * - Rangefinder terrain measurements and validation status
     * - Terrain-relative altitude control performance data
     * - Terrain following navigation accuracy and tracking errors
     * 
     * Logged terrain data applications:
     * - Terrain following flight mode performance analysis
     * - Terrain database accuracy assessment and validation
     * - Rangefinder terrain sensing performance evaluation
     * - Flight path optimization for terrain following operations
     * - Debugging terrain-related navigation issues
     * - Terrain avoidance system effectiveness assessment
     * 
     * @note Terrain logging integrated with main flight data logging system
     * @see terrain_update() for terrain data processing and management
     * @see AP_Logger for comprehensive flight data logging
     * 
     * Source: Terrain operation logging and performance analysis
     */
    void terrain_logging();

    //--------------------------------------------------------------------------
    // PARAMETER TUNING METHODS (Source: ArduCopter/tuning.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Process real-time parameter tuning via RC channels
     * 
     * @details Enables real-time tuning of flight control parameters using
     *          RC transmitter channels, allowing pilots to adjust PID gains,
     *          filter settings, and other parameters during flight for
     *          optimal vehicle performance and handling characteristics.
     * 
     * RC tuning capabilities include:
     * - PID gain adjustment for attitude and position control systems
     * - Filter parameter tuning for noise reduction and control response
     * - Rate and angle limit adjustment for flight envelope control
     * - Motor output scaling and thrust curve modification
     * - Navigation parameter tuning for waypoint following performance
     * - Stabilization parameter adjustment for different flight conditions
     * 
     * Tuning process includes:
     * - RC channel input processing for parameter adjustment commands
     * - Parameter range validation and safety limit enforcement
     * - Real-time parameter updates with immediate effect on control systems
     * - Tuning status indication through telemetry and ground control station
     * - Parameter value logging for tuning session analysis
     * - Automatic parameter saving when tuning sessions are completed
     * 
     * Safety features:
     * - Parameter range limiting to prevent unsafe configurations
     * - Tuning disable during critical flight phases (takeoff, landing)
     * - Emergency revert to safe parameter values if control issues detected
     * - Tuning channel failsafe to prevent runaway parameter changes
     * - Parameter validation to ensure control system stability
     * 
     * Tuning applications:
     * - Flight characteristic optimization for specific missions
     * - Vehicle performance tuning for different payload configurations
     * - Control system adaptation to changing environmental conditions
     * - Real-time optimization during test flights and development
     * - Pilot preference adjustment for different flying styles
     * 
     * @note RC tuning requires careful attention to flight safety and control stability
     * @warning Improper parameter tuning can result in loss of vehicle control
     * @see rc_tuning member for current tuning channel assignment
     * @see Parameter system for persistent parameter storage and management
     * 
     * Source: ArduCopter/tuning.cpp - Real-time RC parameter tuning system
     */
    void tuning();

    //--------------------------------------------------------------------------
    // USER CUSTOMIZATION HOOKS (Source: ArduCopter/UserCode.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Initialize user-defined customizations and extensions
     * 
     * @details Provides a customization hook for user-specific initialization
     *          code that needs to execute during vehicle startup. This allows
     *          users to add custom functionality, initialize external devices,
     *          or configure user-specific parameters without modifying core
     *          ArduPilot code.
     * 
     * User initialization applications:
     * - Custom sensor initialization and configuration
     * - External device communication setup
     * - User-specific parameter initialization
     * - Custom telemetry stream configuration
     * - Integration with external control systems
     * - User-defined safety system initialization
     * 
     * @note Called once during vehicle initialization sequence
     * @warning User code must not block or delay the initialization process
     * @see USERHOOK_VARIABLES for user-defined variable declarations
     * 
     * Source: ArduCopter/UserCode.cpp - User customization framework
     */
    void userhook_init();
    
    /**
     * @brief Execute user code at fast loop rate (400Hz-8kHz)
     * 
     * @details Provides high-frequency execution hook for time-critical
     *          user code that needs to run at the same rate as attitude
     *          control loops. Use with extreme caution as any delays
     *          can affect flight control stability.
     * 
     * Fast loop applications:
     * - High-frequency sensor data processing
     * - Real-time control algorithm extensions
     * - Time-critical external device communication
     * - Custom attitude control modifications
     * 
     * @warning TIME CRITICAL: Code must execute in microseconds to avoid
     *          affecting flight control stability and vehicle safety.
     * @note Called at main attitude control loop rate
     * @see run_rate_controller_main() for fast loop integration
     */
    void userhook_FastLoop();
    
    /**
     * @brief Execute user code at 50Hz rate
     * 
     * @details Provides medium-frequency execution hook for user code
     *          that needs regular but not time-critical execution.
     *          Suitable for most sensor processing and telemetry operations.
     * 
     * 50Hz loop applications:
     * - Regular sensor data processing
     * - Custom telemetry generation
     * - Medium-frequency external device communication
     * - User interface status updates
     * - Custom navigation algorithm extensions
     * 
     * @note Called at 50Hz rate, providing good balance of responsiveness
     *       and computational overhead
     */
    void userhook_50Hz();
    
    /**
     * @brief Execute user code at medium loop rate (typically 10-25Hz)
     * 
     * @details Provides execution hook for user code that requires
     *          moderate frequency updates but is not time-critical.
     *          Appropriate for navigation extensions and system monitoring.
     * 
     * Medium loop applications:
     * - Navigation algorithm extensions
     * - System health monitoring
     * - Data logging customizations
     * - Mission planning modifications
     * - Custom failsafe implementations
     * 
     * @note Execution rate varies based on system load and configuration
     */
    void userhook_MediumLoop();
    
    /**
     * @brief Execute user code at slow loop rate (typically 3.3Hz)
     * 
     * @details Provides low-frequency execution hook for user code that
     *          requires infrequent updates or performs computationally
     *          intensive operations that cannot run at higher frequencies.
     * 
     * Slow loop applications:
     * - Complex data analysis and processing
     * - File I/O and data storage operations
     * - Network communication and web services
     * - System configuration and parameter updates
     * - Long-duration sensor calibration procedures
     * 
     * @note Lower frequency reduces computational load on flight control systems
     */
    void userhook_SlowLoop();
    
    /**
     * @brief Execute user code at very slow loop rate (typically 1Hz)
     * 
     * @details Provides very low-frequency execution hook for user code
     *          that requires minimal update frequency or performs operations
     *          that should not impact flight control performance.
     * 
     * Super slow loop applications:
     * - System health reporting and diagnostics
     * - Long-term data trend analysis
     * - Periodic system maintenance operations
     * - Low-priority telemetry and status reporting
     * - Background data processing and cleanup
     * 
     * @note Lowest frequency hook with minimal impact on system performance
     */
    void userhook_SuperSlowLoop();
    
    /**
     * @brief Handle user-defined auxiliary switch 1 state changes
     * 
     * @param ch_flag Current switch position (LOW, MIDDLE, HIGH)
     * 
     * @details Provides customization hook for auxiliary switch 1 functionality,
     *          allowing users to define custom actions for different switch
     *          positions without modifying core RC channel processing.
     * 
     * Switch applications:
     * - Custom flight mode activation
     * - User-defined safety system control
     * - External device enable/disable control
     * - Custom payload operation control
     * - User interface and status indication control
     * 
     * @see RC_Channel::AuxSwitchPos for switch position definitions
     */
    void userhook_auxSwitch1(const RC_Channel::AuxSwitchPos ch_flag);
    
    /**
     * @brief Handle user-defined auxiliary switch 2 state changes
     * 
     * @param ch_flag Current switch position (LOW, MIDDLE, HIGH)
     * 
     * @details Provides customization hook for auxiliary switch 2 functionality,
     *          enabling custom user actions for different switch positions.
     * 
     * @see userhook_auxSwitch1() for detailed switch applications
     * @see RC_Channel::AuxSwitchPos for switch position definitions
     */
    void userhook_auxSwitch2(const RC_Channel::AuxSwitchPos ch_flag);
    
    /**
     * @brief Handle user-defined auxiliary switch 3 state changes
     * 
     * @param ch_flag Current switch position (LOW, MIDDLE, HIGH)
     * 
     * @details Provides customization hook for auxiliary switch 3 functionality,
     *          enabling custom user actions for different switch positions.
     * 
     * @see userhook_auxSwitch1() for detailed switch applications
     * @see RC_Channel::AuxSwitchPos for switch position definitions
     */
    void userhook_auxSwitch3(const RC_Channel::AuxSwitchPos ch_flag);

    //==============================================================================
    // FLIGHT MODE INSTANCES (Source: ArduCopter/mode*.cpp implementations)
    //==============================================================================
    
    /** @brief Manual acrobatic flight mode with rate control and no stabilization assistance */
#if MODE_ACRO_ENABLED
#if FRAME_CONFIG == HELI_FRAME
    /** @brief Helicopter-specific acrobatic mode with collective pitch control */
    ModeAcro_Heli mode_acro;
#else
    /** @brief Multicopter acrobatic mode with full manual control authority */
    ModeAcro mode_acro;
#endif
#endif

    /** @brief Altitude hold mode maintaining constant altitude with manual horizontal control */
    ModeAltHold mode_althold;

    /** @brief Fully autonomous mode executing pre-programmed missions with waypoint navigation */
#if MODE_AUTO_ENABLED
    ModeAuto mode_auto;
#endif

    /** @brief Automatic PID tuning mode for optimizing vehicle flight characteristics */
#if AUTOTUNE_ENABLED
    ModeAutoTune mode_autotune;
#endif

    /** @brief Emergency brake mode for rapid deceleration and immediate stop */
#if MODE_BRAKE_ENABLED
    ModeBrake mode_brake;
#endif

    /** @brief Circular flight pattern mode for surveillance and inspection operations */
#if MODE_CIRCLE_ENABLED
    ModeCircle mode_circle;
#endif

    /** @brief Drift mode allowing coordinated turns similar to fixed-wing aircraft */
#if MODE_DRIFT_ENABLED
    ModeDrift mode_drift;
#endif

    /** @brief Automated flip/roll maneuver mode for aerobatic demonstrations */
#if MODE_FLIP_ENABLED
    ModeFlip mode_flip;
#endif

    /** @brief Follow mode for autonomous tracking of moving targets or vehicles */
#if MODE_FOLLOW_ENABLED
    ModeFollow mode_follow;
#endif

    /** @brief Guided mode accepting external navigation commands from companion computers */
#if MODE_GUIDED_ENABLED
    ModeGuided mode_guided;
    /** @brief Runtime-registered custom guided modes for scripting and external control */
#if AP_SCRIPTING_ENABLED
    ModeGuidedCustom *mode_guided_custom[5];
#endif
#endif

    /** @brief Autonomous landing mode with precision landing and ground effect compensation */
    ModeLand mode_land;

    /** @brief Position hold mode maintaining 3D position with wind compensation */
#if MODE_LOITER_ENABLED
    ModeLoiter mode_loiter;
#endif

    /** @brief Position hold with pilot control override capability for enhanced safety */
#if MODE_POSHOLD_ENABLED
    ModePosHold mode_poshold;
#endif

    /** @brief Return to launch mode with automatic navigation and landing */
#if MODE_RTL_ENABLED
    ModeRTL mode_rtl;
#endif

    /** @brief Basic attitude stabilization mode with pilot control input */
#if FRAME_CONFIG == HELI_FRAME
    /** @brief Helicopter-specific stabilize mode with collective pitch and cyclic control */
    ModeStabilize_Heli mode_stabilize;
#else
    /** @brief Multicopter stabilize mode with throttle control and attitude stabilization */
    ModeStabilize mode_stabilize;
#endif

    /** @brief Sport mode with enhanced aggressiveness and rate control for aerobatic flying */
#if MODE_SPORT_ENABLED
    ModeSport mode_sport;
#endif

    /** @brief System identification mode for flight dynamics analysis and modeling */
#if MODE_SYSTEMID_ENABLED
    ModeSystemId mode_systemid;
#endif

    /** @brief ADSB avoidance mode for collision avoidance with manned aircraft */
#if AP_ADSB_AVOIDANCE_ENABLED
    ModeAvoidADSB mode_avoid_adsb;
#endif

    /** @brief Throw mode for hand-launched vehicles with automatic stabilization recovery */
#if MODE_THROW_ENABLED
    ModeThrow mode_throw;
#endif

    /** @brief Guided mode operation without GPS using optical flow or other positioning */
#if MODE_GUIDED_NOGPS_ENABLED
    ModeGuidedNoGPS mode_guided_nogps;
#endif

    /** @brief Smart return to launch using stored flight path for obstacle avoidance */
#if MODE_SMARTRTL_ENABLED
    ModeSmartRTL mode_smartrtl;
#endif

    /** @brief Flow hold mode using optical flow sensor for GPS-independent position control */
#if MODE_FLOWHOLD_ENABLED
    ModeFlowHold mode_flowhold;
#endif

    /** @brief ZigZag mode for automated survey and mapping operations */
#if MODE_ZIGZAG_ENABLED
    ModeZigZag mode_zigzag;
#endif

    /** @brief Autorotation mode for helicopter emergency landing procedures */
#if MODE_AUTOROTATE_ENABLED
    ModeAutorotate mode_autorotate;
#endif

    /** @brief Turtle mode for multicopter self-recovery when inverted */
#if MODE_TURTLE_ENABLED
    ModeTurtle mode_turtle;
#endif

    //--------------------------------------------------------------------------
    // FLIGHT MODE MANAGEMENT METHODS (Source: ArduCopter/mode.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Get flight mode instance from mode number
     * 
     * @param mode Flight mode number to convert to instance
     * @return Pointer to mode instance, nullptr if invalid mode
     * 
     * @details Converts a flight mode number to the corresponding mode instance
     *          pointer, enabling dynamic mode switching and mode-specific
     *          functionality access. Used internally by the mode management
     *          system to translate numeric mode identifiers to concrete objects.
     * 
     * @note Returns nullptr for disabled or invalid modes
     * @see Mode::Number enum for available mode identifiers
     * @warning Mode instances are compile-time configured based on feature flags
     */
    Mode *mode_from_mode_num(const Mode::Number mode);
    
    /**
     * @brief Execute flight mode transition procedures
     * 
     * @param[in,out] old_flightmode Reference to current mode being exited
     * @param[in,out] new_flightmode Reference to new mode being entered
     * 
     * @details Manages the complete flight mode transition process including
     *          cleanup of the previous mode and initialization of the new mode.
     *          Ensures proper state transitions and maintains flight safety
     *          during mode changes.
     * 
     * Mode transition includes:
     * - Previous mode cleanup and exit procedures
     * - State validation for safe mode transitions
     * - New mode initialization and entry procedures
     * - Parameter validation and safety checks
     * - Control authority transfer between modes
     * 
     * @note Mode transitions are atomic operations for flight safety
     * @warning Failed mode transitions may result in emergency mode activation
     */
    void exit_mode(Mode *&old_flightmode, Mode *&new_flightmode);

    //--------------------------------------------------------------------------
    // FAST RATE CONTROLLER STATE (Source: High-frequency control system)
    //--------------------------------------------------------------------------
    
    /** @brief Flag indicating if fast rate controller thread has been started */
    bool started_rate_thread;
    
    /** @brief Flag indicating if fast rate controller thread is currently active */
    bool using_rate_thread;

public:
    //--------------------------------------------------------------------------
    // SAFETY SYSTEM METHODS (Source: ArduCopter/failsafe.cpp)
    //--------------------------------------------------------------------------
    
    /**
     * @brief Execute comprehensive failsafe system monitoring
     * 
     * @details Performs systematic monitoring of all critical system parameters
     *          and triggers appropriate failsafe responses when unsafe conditions
     *          are detected. This is the central coordination point for all
     *          vehicle safety systems and emergency response procedures.
     * 
     * Failsafe monitoring includes:
     * - RC transmitter signal monitoring and timeout detection
     * - Ground control station communication health checks
     * - Battery voltage, current, and capacity monitoring
     * - GPS navigation accuracy and availability assessment
     * - Extended Kalman Filter health and consistency checks
     * - Sensor system health monitoring and error detection
     * - Terrain data availability for terrain-following operations
     * - ADSB collision avoidance system integration
     * 
     * Failsafe response hierarchy:
     * 1. **Warning Stage**: Visual and audio alerts to pilot/operator
     * 2. **Action Stage**: Automatic safety mode engagement (RTL, Land, etc.)
     * 3. **Emergency Stage**: Immediate protective actions (motor cutoff, parachute)
     * 4. **Critical Stage**: System termination for catastrophic failures
     * 
     * Response action prioritization (highest to lowest priority):
     * - TERMINATE: Immediate motor shutdown for critical failures
     * - LAND: Emergency landing at current location
     * - RTL: Return to launch location and land
     * - SMARTRTL_LAND: Smart return path with emergency landing
     * - SMARTRTL: Smart return path to launch location
     * - NONE: Continue operation with warning notifications
     * 
     * @warning SAFETY CRITICAL: This function directly affects flight safety.
     *          Any modifications must be thoroughly tested and validated to
     *          ensure proper failsafe behavior under all conditions.
     * 
     * @note Called at 50Hz rate to provide rapid response to safety-critical
     *       conditions while maintaining system performance
     * @note Integrates with all major vehicle subsystems for comprehensive
     *       safety monitoring and coordinated failure response
     * 
     * @see _failsafe_priorities[] for complete action priority hierarchy
     * @see any_failsafe_triggered() for aggregated failsafe status
     * @see failsafe member struct for individual failsafe state flags
     * @see do_failsafe_action() for failsafe response execution
     * 
     * Source: ArduCopter/failsafe.cpp - Comprehensive safety system implementation
     *         ArduCopter/events.cpp - Specific failsafe event handlers
     *         ArduCopter/ekf_check.cpp - EKF health monitoring
     */
    void failsafe_check();
};

extern Copter copter;

using AP_HAL::millis;
using AP_HAL::micros;
