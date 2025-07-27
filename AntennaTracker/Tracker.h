/**
 * @file Tracker.h
 * @brief AntennaTracker Main Class - Autonomous antenna tracking system for UAVs
 * 
 * @details This file defines the main Tracker class which implements an autonomous
 *          antenna tracking system for UAVs and other vehicles. The AntennaTracker
 *          automatically orients directional antennas (yaw and pitch) to maintain
 *          optimal communication links with remote vehicles.
 * 
 *          The system extends the AP_Vehicle base class to provide:
 *          - Real-time vehicle position tracking via MAVLink telemetry
 *          - Precision servo control for antenna positioning (0.1-degree accuracy)
 *          - Multiple tracking modes: Auto, Manual, Scan, Guided, Stop
 *          - Failsafe mechanisms for communication loss and hardware failures
 *          - Integration with ArduPilot ecosystem (GCS, logging, parameters)
 * 
 * @author Matthew Ridley, Andrew Tridgell
 * @copyright GNU General Public License v3.0 or later
 * @version 4.5+
 * 
 * @see https://ardupilot.org/antennatracker/ - Complete documentation
 * @see AP_Vehicle - Base vehicle class providing core ArduPilot functionality
 * @see Mode - Base class for tracking mode implementations
 * 
 * @note This system requires calibrated compass and GPS for accurate tracking
 * @warning Improper antenna range limits can cause mechanical damage to servos
 * 
 * Lead developers: Matthew Ridley and Andrew Tridgell
 * Please contribute your ideas! See https://ardupilot.org/dev for details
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
#pragma once

////////////////////////////////////////////////////////////////////////////////
// Header includes
////////////////////////////////////////////////////////////////////////////////

#include <cmath>
#include <stdarg.h>
#include <stdio.h>

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>        // ArduPilot Mega Vector/Matrix math Library
#include <AP_AHRS/AP_AHRS.h>         // ArduPilot Mega DCM Library
#include <Filter/Filter.h>                     // Filter library

#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>       // main loop scheduler
#include <AP_NavEKF2/AP_NavEKF2.h>
#include <AP_NavEKF3/AP_NavEKF3.h>

#include <SRV_Channel/SRV_Channel.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <AP_Mission/AP_Mission.h>
#include <AP_BattMonitor/AP_BattMonitor.h> // Battery monitor library

// Configuration
#include "config.h"
#include "defines.h"

#include "RC_Channel_Tracker.h"
#include "Parameters.h"
#include "GCS_MAVLink_Tracker.h"
#include "GCS_Tracker.h"

#include "AP_Arming_Tracker.h"

#include "mode.h"

/**
 * @brief Main AntennaTracker class implementing autonomous antenna pointing system
 * 
 * @details The Tracker class extends AP_Vehicle to provide specialized functionality
 *          for autonomous antenna tracking applications. This system maintains optimal
 *          antenna orientation toward a target vehicle by continuously calculating
 *          and adjusting yaw/pitch servo positions based on vehicle telemetry.
 * 
 *          Key architectural features:
 *          - Inherits from AP_Vehicle for ArduPilot ecosystem integration
 *          - Implements real-time control loops at 50Hz for smooth tracking
 *          - Supports multiple servo types: Position, On/Off, Continuous Rotation
 *          - Provides comprehensive failsafe mechanisms for communication loss
 *          - Integrates with standard ArduPilot components (GCS, logging, parameters)
 * 
 *          The system architecture follows the ArduPilot design patterns:
 *          - Scheduler-based task execution with prioritized callbacks
 *          - Parameter system integration for persistent configuration
 *          - MAVLink protocol for telemetry and ground control station communication
 *          - Mode-based state machine for operational flexibility
 * 
 * @note This class requires proper initialization sequence via init_ardupilot()
 * @warning Servo limits must be configured correctly to prevent mechanical damage
 * 
 * @see AP_Vehicle - Base class providing core ArduPilot functionality
 * @see Mode - Base class for tracking mode implementations  
 * @see Parameters - Configuration parameter definitions
 * @see GCS_Tracker - Ground control station communication interface
 * 
 * Source: /AntennaTracker/Tracker.h
 */
class Tracker : public AP_Vehicle {
public:
    friend class GCS_MAVLINK_Tracker;
    friend class GCS_Tracker;
    friend class Parameters;
    friend class ModeAuto;
    friend class ModeGuided;
    friend class Mode;

    /**
     * @brief Arms the antenna tracking servos for active control
     * 
     * @details Enables servo control outputs allowing the antenna tracking system
     *          to actively position the antenna. This is a safety-critical operation
     *          that must only be performed after successful pre-arm checks.
     * 
     *          The arming process:
     *          1. Validates all pre-arm safety checks via AP_Arming_Tracker
     *          2. Enables servo outputs on configured yaw/pitch channels
     *          3. Initializes servo position filters and control loops
     *          4. Sets internal armed state for tracking operations
     * 
     * @note Servos will remain disarmed if any pre-arm check fails
     * @warning Only call after successful completion of pre-arm safety checks
     * @warning Ensure antenna mechanical limits are properly configured
     * 
     * @see disarm_servos() - Corresponding disarm operation
     * @see AP_Arming_Tracker - Pre-arm safety check implementation
     * @see prepare_servos() - Servo initialization and calibration
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void arm_servos();

    /**
     * @brief Disarms the antenna tracking servos stopping active control
     * 
     * @details Disables servo control outputs placing the antenna system in a
     *          safe, inactive state. Servos will either hold their last position
     *          or return to configured disarmed positions based on SERVO_TYPE
     *          parameter configuration.
     * 
     *          The disarming process:
     *          1. Stops all active tracking operations
     *          2. Sets servo outputs based on PWM_DISARMED configuration
     *          3. Clears internal armed state
     *          4. Logs disarm event for analysis
     * 
     *          Automatic disarming occurs when:
     *          - Communication with target vehicle is lost (>5 seconds)
     *          - Battery voltage falls below critical threshold
     *          - Hardware failures are detected (servo feedback, sensors)
     *          - Manual disarm command received via GCS or RC
     * 
     * @note Safe to call multiple times without side effects
     * @note Does not affect other vehicle systems (GPS, compass, logging)
     * 
     * @see arm_servos() - Corresponding arm operation
     * @see handle_battery_failsafe() - Automatic disarm trigger
     * @see PWMDisarmed - Disarmed servo position configuration
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void disarm_servos();

private:
    // ========================================================================
    // CORE SYSTEM COMPONENTS
    // ========================================================================
    
    /**
     * @brief Main parameter storage and configuration management
     * @details Global parameter instance containing all configurable settings
     *          for the antenna tracker system. Parameters are persistent across
     *          power cycles and include servo limits, tracking behavior, and
     *          hardware calibration values.
     * @see Parameters.h - Complete parameter definitions and documentation
     */
    Parameters g;

    /**
     * @brief System startup timestamp in milliseconds
     * @details Records the system boot time for calculating uptime and
     *          initialization timeouts. Used for startup sequencing and
     *          diagnostic reporting.
     * @note Set during init_ardupilot() execution
     */
    uint32_t start_time_ms = 0;

    // ========================================================================
    // CONTROL CHANNEL INTERFACES
    // ========================================================================
    
    /**
     * @brief Radio control input channels for manual antenna control
     * @details Specialized RC channel implementation supporting manual override
     *          of antenna tracking. Channels 1-2 typically control yaw/pitch
     *          with additional channels for mode switching and auxiliary functions.
     * @see RC_Channel_Tracker - Tracker-specific RC channel implementation
     * @see config.h - Default channel assignments (CH_YAW, CH_PITCH)
     */
    RC_Channels_Tracker rc_channels;
    
    /**
     * @brief Servo output channels for antenna positioning
     * @details Manages PWM output channels connected to antenna positioning servos.
     *          Supports multiple servo types (position, on/off, continuous rotation)
     *          with configurable limits and trimming.
     * @see SRV_Channel - Generic servo channel implementation
     * @see init_servos() - Servo initialization and configuration
     */
    SRV_Channels servo_channels;

    // ========================================================================
    // SERVO OUTPUT FILTERING
    // ========================================================================
    
    /**
     * @brief Low-pass filter for yaw servo output smoothing
     * @details Filters yaw servo commands to reduce mechanical stress and
     *          improve tracking smoothness. Configured at SERVO_OUT_FILT_HZ (0.1Hz)
     *          to eliminate high-frequency oscillations while maintaining
     *          responsive tracking performance.
     * @see SERVO_OUT_FILT_HZ - Filter cutoff frequency definition
     * @see update_yaw_servo() - Filter application in servo control loop
     */
    LowPassFilterFloat yaw_servo_out_filt;
    
    /**
     * @brief Low-pass filter for pitch servo output smoothing  
     * @details Filters pitch servo commands to reduce mechanical wear and
     *          eliminate control loop induced oscillations. Same characteristics
     *          as yaw filter for consistent tracking behavior.
     * @see SERVO_OUT_FILT_HZ - Filter cutoff frequency definition
     * @see update_pitch_servo() - Filter application in servo control loop
     */
    LowPassFilterFloat pitch_servo_out_filt;

    /**
     * @brief Yaw servo filter initialization status flag
     * @details Tracks whether the yaw servo output filter has been properly
     *          initialized with valid servo position data. Prevents transient
     *          behavior during system startup.
     * @note Set to true after first valid servo command
     */
    bool yaw_servo_out_filt_init = false;
    
    /**
     * @brief Pitch servo filter initialization status flag
     * @details Tracks whether the pitch servo output filter has been properly
     *          initialized with valid servo position data. Prevents startup
     *          transients and ensures smooth tracking initiation.
     * @note Set to true after first valid servo command
     */
    bool pitch_servo_out_filt_init = false;

    // ========================================================================
    // COMMUNICATION AND TELEMETRY
    // ========================================================================
    
    /**
     * @brief Ground Control Station communication manager (private instance)
     * @details Internal GCS instance - use gcs() accessor method instead of
     *          direct access to ensure proper initialization and state management.
     * @warning Direct access bypasses safety checks - always use gcs() method
     * @see gcs() - Safe accessor method for GCS communication
     */
    GCS_Tracker _gcs; // avoid using this; use gcs()
    
    /**
     * @brief Safe accessor for Ground Control Station interface
     * @details Provides controlled access to the GCS communication system
     *          handling MAVLink protocol implementation, telemetry streaming,
     *          and command processing for antenna tracker operations.
     * @return Reference to initialized GCS_Tracker instance
     * @see GCS_Tracker - Implementation of tracker-specific GCS functionality
     * @see GCS_MAVLink - Base MAVLink protocol implementation
     */
    GCS_Tracker &gcs() { return _gcs; }

    // ========================================================================
    // POWER MANAGEMENT AND MONITORING
    // ========================================================================
    
    /**
     * @brief Battery monitoring and failsafe management system
     * @details Comprehensive battery monitoring supporting voltage, current, and
     *          capacity tracking with configurable failsafe thresholds. 
     *          Automatically triggers servo disarming when battery levels become
     *          critical to prevent equipment damage from unexpected shutdown.
     * 
     *          Configuration parameters:
     *          - MASK_LOG_CURRENT: Enables battery current logging
     *          - handle_battery_failsafe: Callback for critical battery conditions
     * 
     * @warning Critical battery conditions trigger automatic servo disarming
     * @see handle_battery_failsafe() - Battery emergency response handler
     * @see AP_BattMonitor - Core battery monitoring implementation
     */
    AP_BattMonitor battery{MASK_LOG_CURRENT,
                           FUNCTOR_BIND_MEMBER(&Tracker::handle_battery_failsafe, void, const char*, const int8_t),
                           nullptr};
    
    /**
     * @brief Current tracker GPS position and altitude
     * @details Stores the current location of the antenna tracker system used
     *          for calculating bearing and elevation angles to target vehicles.
     *          Updated from GPS sensor data and used in tracking calculations.
     * @note Accuracy depends on GPS receiver quality and satellite availability
     * @see update_tracker_position() - GPS position update mechanism
     */
    Location current_loc;

    // ========================================================================
    // OPERATIONAL MODE MANAGEMENT
    // ========================================================================
    
    /**
     * @brief Converts mode number enumeration to mode object pointer
     * @param num Mode number from Mode::Number enumeration
     * @return Pointer to corresponding mode implementation object
     * @details Maps mode enumeration values to their concrete implementation
     *          objects, enabling dynamic mode switching via numeric identifiers.
     *          Used by GCS commands and parameter-based mode configuration.
     * @see Mode::Number - Available mode enumeration values
     */
    Mode *mode_from_mode_num(enum Mode::Number num);

    /**
     * @brief Current active tracking mode pointer
     * @details Points to the currently active mode implementation controlling
     *          antenna tracking behavior. Initialized to mode_initialising
     *          during system startup, then switched based on user commands
     *          or automatic conditions.
     * @note Always points to a valid mode object - never nullptr
     * @see set_mode() - Mode transition mechanism
     */
    Mode *mode = &mode_initialising;

    // ========================================================================
    // MODE IMPLEMENTATION INSTANCES
    // ========================================================================
    
    /**
     * @brief Autonomous tracking mode - follows vehicle telemetry automatically
     * @details Continuously calculates and applies antenna pointing angles based
     *          on received vehicle position telemetry. Primary operational mode
     *          for active tracking missions.
     * @see ModeAuto - Implementation details and tracking algorithms
     */
    ModeAuto mode_auto;
    
    /**
     * @brief System initialization mode - startup and calibration sequence
     * @details Active during system startup while sensors initialize and
     *          pre-arm checks complete. Servos remain disarmed until transition
     *          to operational mode.
     * @see ModeInitialising - Startup sequence implementation
     */
    ModeInitialising mode_initialising;
    
    /**
     * @brief Manual control mode - direct RC input control of antenna position
     * @details Allows direct manual control of antenna position via RC transmitter
     *          inputs. Useful for initial setup, testing, and manual operations.
     * @see ModeManual - Manual control implementation
     */
    ModeManual mode_manual;
    
    /**
     * @brief Guided mode - external command-driven antenna positioning
     * @details Accepts pointing commands from GCS or companion computer for
     *          programmatic antenna control. Used for scripted operations
     *          and integration with external control systems.
     * @see ModeGuided - External command processing implementation
     */
    ModeGuided mode_guided;
    
    /**
     * @brief Scan mode - systematic antenna pattern scanning
     * @details Performs systematic scanning patterns across configured antenna
     *          range limits. Used for manual target acquisition or communication
     *          link optimization when target vehicle location is unknown.
     * @see ModeScan - Scanning pattern implementation
     */
    ModeScan mode_scan;
    
    /**
     * @brief Servo test mode - individual servo movement testing
     * @details Enables individual servo testing and calibration without active
     *          tracking logic. Used for system setup and troubleshooting.
     * @see ModeServoTest - Servo testing and calibration utilities
     */
    ModeServoTest mode_servotest;
    
    /**
     * @brief Stop mode - holds current antenna position without movement
     * @details Maintains current antenna position without active tracking or
     *          scanning. Used as safe mode during communication loss or when
     *          halting operations while keeping servos armed.
     * @see ModeStop - Position hold implementation
     */
    ModeStop mode_stop;

    // ========================================================================
    // TARGET VEHICLE STATE TRACKING
    // ========================================================================
    
    /**
     * @brief Complete target vehicle state information for tracking calculations
     * @details Comprehensive vehicle state structure containing all information
     *          required for accurate antenna pointing calculations. Updated via
     *          MAVLink telemetry messages from the target vehicle.
     * 
     *          Data freshness is critical - stale vehicle data triggers failsafe
     *          conditions after TRACKING_TIMEOUT_MS (5 seconds) without updates.
     * 
     * @warning Stale vehicle data (>5 seconds) triggers tracking failsafe
     * @see TRACKING_TIMEOUT_MS - Maximum allowed data age before failsafe
     * @see tracking_update_position() - Vehicle position update mechanism
     */
    struct {
        /**
         * @brief Vehicle location data validity flag
         * @details true when valid location data has been received and processed.
         *          false during startup or communication loss conditions.
         *          Used to prevent tracking attempts with invalid position data.
         */
        bool location_valid;
        
        /**
         * @brief Current vehicle GPS position (primary tracking reference)
         * @details Vehicle location in GPS coordinates with:
         *          - Latitude/longitude in degrees * 10^7 (1E-7 degree resolution)
         *          - Altitude in meters * 100 (centimeter resolution)
         *          Updated from GLOBAL_POSITION_INT MAVLink messages.
         */
        Location location;
        
        /**
         * @brief Estimated vehicle position with prediction filtering
         * @details Filtered and predicted vehicle location incorporating velocity
         *          data for smoother tracking and reduced lag. Used when position
         *          updates are infrequent or for predictive tracking algorithms.
         */
        Location location_estimate;
        
        /**
         * @brief Last position update timestamp (microsecond precision)
         * @details High-resolution timestamp of most recent vehicle position update.
         *          Used for calculating data age and detecting communication timeouts.
         *          Critical for failsafe timing calculations.
         */
        uint32_t last_update_us;
        
        /**
         * @brief Last position update timestamp (millisecond precision)  
         * @details Standard resolution timestamp for general timing operations.
         *          More convenient than microsecond timestamp for most calculations
         *          while maintaining adequate precision for tracking requirements.
         */
        uint32_t last_update_ms;
        
        /**
         * @brief Target vehicle velocity vector in m/s
         * @details Three-dimensional velocity vector (North-East-Down frame)
         *          used for predictive tracking and lead angle calculations.
         *          Improves tracking accuracy for fast-moving vehicles.
         */
        Vector3f vel;
        
        /**
         * @brief Vehicle altitude relative to home/takeoff point
         * @details Relative altitude in meters * 100 (centimeter resolution)
         *          referenced to vehicle takeoff location. Used for elevation
         *          angle calculations when absolute altitude accuracy is not
         *          critical or unavailable.
         */
        int32_t relative_alt;
    } vehicle;

    // ========================================================================
    // NAVIGATION CONTROLLER STATE
    // ========================================================================
    
    /**
     * @brief Navigation controller state and tracking calculation results
     * @details Complete navigation state containing all calculated tracking
     *          parameters and control system status. Updated continuously
     *          during active tracking operations at 50Hz rate.
     * 
     *          Contains both calculated tracking angles and error metrics
     *          used by the control system to achieve precise antenna pointing.
     *          All angular measurements use consistent units and reference frames.
     * 
     * @note All angular measurements referenced to North-East-Down coordinate frame
     * @see update_tracking() - Navigation state calculation and update mechanism
     * @see update_bearing_and_distance() - Geometric calculation implementation
     */
    struct NavStatus {
        /**
         * @brief Bearing angle to target vehicle in centi-degrees
         * @details Horizontal bearing from tracker to target vehicle measured
         *          clockwise from North (0-35999 centi-degrees). Primary yaw
         *          control reference for antenna positioning.
         *          Resolution: 0.01 degrees (1 centi-degree)
         */
        float bearing;
        
        /**
         * @brief Direct distance to target vehicle in meters
         * @details Straight-line distance from tracker to target vehicle position.
         *          Used for elevation angle calculations and minimum distance
         *          enforcement (DISTANCE_MIN_DEFAULT = 5.0m).
         */
        float distance;
        
        /**
         * @brief Elevation angle to target vehicle in degrees
         * @details Pitch angle from horizontal to target vehicle (±90 degrees).
         *          Positive values indicate vehicle above tracker horizon,
         *          negative values indicate vehicle below horizon.
         *          Primary pitch control reference.
         */
        float pitch;
        
        /**
         * @brief Pitch axis tracking error in centi-degrees
         * @details Difference between desired pitch angle and current antenna
         *          pitch position. Used by control system for servo positioning.
         *          Positive error indicates antenna needs to pitch up.
         */
        float angle_error_pitch;
        
        /**
         * @brief Yaw axis tracking error in centi-degrees  
         * @details Difference between desired yaw angle and current antenna
         *          yaw position. Used by control system for servo positioning.
         *          Sign indicates required rotation direction.
         */
        float angle_error_yaw;
        
        /**
         * @brief Altitude difference using barometric reference (meters)
         * @details Altitude difference between tracker and vehicle based on
         *          barometric altitude measurements. Positive values indicate
         *          vehicle is above tracker. May differ from GPS altitude
         *          due to atmospheric pressure variations.
         */
        float alt_difference_baro;
        
        /**
         * @brief Altitude difference using GPS reference (meters)
         * @details Altitude difference between tracker and vehicle based on
         *          GPS altitude measurements. Generally more consistent than
         *          barometric altitude but lower resolution. Positive values
         *          indicate vehicle is above tracker.
         */
        float alt_difference_gps;
        
        /**
         * @brief Altitude calibration offset in meters
         * @details Calibration offset added to tracker altitude to align
         *          altitude measurements with vehicle barometer reference.
         *          Compensates for barometric pressure differences between
         *          tracker and target vehicle locations.
         */
        float altitude_offset;
        
        /**
         * @brief Manual yaw control override status
         * @details true when tracker yaw axis is under direct manual control
         *          via RC transmitter input. Disables automatic yaw tracking
         *          algorithms while allowing manual antenna positioning.
         */
        bool manual_control_yaw         : 1;
        
        /**
         * @brief Manual pitch control override status
         * @details true when tracker pitch axis is under direct manual control
         *          via RC transmitter input. Disables automatic pitch tracking
         *          while allowing manual antenna elevation adjustment.
         */
        bool manual_control_pitch       : 1;
        
        /**
         * @brief Altitude calibration requirement flag
         * @details true when tracker altitude has not been determined or
         *          calibrated (typically true after startup). System requires
         *          GPS lock and altitude calibration before accurate elevation
         *          angle calculations are possible.
         */
        bool need_altitude_calibration  : 1;
        
        /**
         * @brief Scan mode pitch direction control
         * @details Controls direction of pitch movement during SCAN mode
         *          operation. true reverses normal pitch scan direction.
         *          Automatically toggles at scan limits to create systematic
         *          coverage patterns.
         */
        bool scan_reverse_pitch         : 1;
        
        /**
         * @brief Scan mode yaw direction control
         * @details Controls direction of yaw movement during SCAN mode
         *          operation. true reverses normal yaw scan direction.
         *          Automatically toggles at scan limits for complete area
         *          coverage.
         */
        bool scan_reverse_yaw           : 1;
    } nav_status;

    // ========================================================================
    // PARAMETER SYSTEM INTEGRATION
    // ========================================================================
    
    /**
     * @brief Parameter system loader and manager instance
     * @details Initializes and manages the parameter system using the var_info
     *          table containing all tracker configuration parameters. Provides
     *          persistent storage and validation for all configurable settings.
     * @see var_info - Parameter metadata table definition
     * @see AP_Param - Core parameter system implementation
     */
    AP_Param param_loader{var_info};

    // ========================================================================
    // SYSTEM STATE FLAGS
    // ========================================================================
    
    /**
     * @brief Target vehicle acquisition status flag
     * @details true when a target vehicle has been successfully identified
     *          and is being actively tracked. false during startup or when
     *          no valid target vehicle has been acquired.
     * @note Does not indicate data freshness - check vehicle.last_update_ms
     */
    bool target_set = false;
    
    /**
     * @brief Stationary tracker operation mode flag
     * @details true when using fixed tracker location from startup position.
     *          false when tracker location is continuously updated from GPS.
     *          Stationary mode improves tracking accuracy for fixed installations.
     * @note Fixed location reduces GPS-induced tracking jitter
     */
    bool stationary = true; // are we using the start lat and log?

    // ========================================================================
    // STATIC SYSTEM CONFIGURATION TABLES
    // ========================================================================
    
    /**
     * @brief Scheduler task table defining periodic system operations
     * @details Static table containing all scheduled tasks with execution
     *          frequencies and priorities. Defines the real-time control
     *          structure for antenna tracking operations.
     * @see get_scheduler_tasks() - Task table accessor implementation
     * @see AP_Scheduler::Task - Task definition structure
     */
    static const AP_Scheduler::Task scheduler_tasks[];
    
    /**
     * @brief Parameter metadata table for persistent configuration
     * @details Static table containing metadata for all configurable parameters
     *          including data types, storage locations, and validation rules.
     *          Used by AP_Param system for persistent storage management.
     * @see Parameters.h - Parameter definitions and descriptions
     * @see AP_Param::Info - Parameter metadata structure
     */
    static const AP_Param::Info var_info[];
    
    /**
     * @brief Data logging message structure definitions
     * @details Static table defining custom log message formats for antenna
     *          tracker specific data logging. Includes vehicle position,
     *          barometric data, and tracking performance metrics.
     * @see Log.cpp - Logging implementation and message formatting
     * @see LogStructure - Log message definition structure
     */
    static const struct LogStructure log_structure[];

    // ========================================================================
    // CORE SYSTEM METHODS - Tracker.cpp
    // ========================================================================
    
    /**
     * @brief Provides scheduler task table for real-time execution framework
     * @param[out] tasks Reference to task table pointer
     * @param[out] task_count Number of tasks in the table  
     * @param[out] log_bit Logging bitmask for task execution
     * 
     * @details Overrides AP_Vehicle method to provide tracker-specific task
     *          scheduling configuration. Defines all periodic tasks including
     *          sensor updates, tracking calculations, and telemetry transmission.
     * 
     *          Key scheduled tasks:
     *          - Sensor data acquisition (50Hz)
     *          - Tracking calculations and servo updates (50Hz)
     *          - Telemetry transmission (variable rate)
     *          - System health monitoring (1Hz)
     *          - Data logging (configurable rate)
     * 
     * @note Called during scheduler initialization in setup() phase
     * @see scheduler_tasks - Static task table definition
     * @see AP_Scheduler - Real-time task scheduling implementation
     * 
     * Source: /AntennaTracker/Tracker.cpp
     */
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                             uint8_t &task_count,
                             uint32_t &log_bit) override;
    
    /**
     * @brief One-second interval maintenance and status update loop
     * 
     * @details Performs periodic maintenance tasks executed every second:
     *          - System uptime calculations and reporting
     *          - Battery monitoring and failsafe checks
     *          - Communication link health assessment  
     *          - Vehicle tracking timeout detection
     *          - LED status indicator updates
     *          - Performance statistics collection
     * 
     * @note Scheduled at 1Hz rate via scheduler_tasks table
     * @see stats_update() - Performance statistics collection
     * @see handle_battery_failsafe() - Battery monitoring integration
     * 
     * Source: /AntennaTracker/Tracker.cpp
     */
    void one_second_loop();
    
    /**
     * @brief Ten hertz data logging operations
     * 
     * @details Performs medium-rate data logging operations at 10Hz:
     *          - Vehicle position and tracking data logging
     *          - Navigation controller state recording
     *          - Servo position and command logging
     *          - System health metrics recording
     * 
     *          Balances data completeness with storage efficiency by logging
     *          important but not time-critical data at reduced rates.
     * 
     * @note Scheduled at 10Hz rate via scheduler_tasks table
     * @see should_log() - Logging enable/disable check mechanism
     * @see Log_Write_Attitude() - Attitude data logging implementation
     * 
     * Source: /AntennaTracker/Tracker.cpp
     */
    void ten_hz_logging_loop();
    
    /**
     * @brief Updates system performance statistics and diagnostics
     * 
     * @details Collects and updates performance metrics including:
     *          - Main loop execution timing
     *          - CPU utilization measurements
     *          - Memory usage statistics
     *          - Task scheduling performance
     *          - Communication throughput metrics
     * 
     *          Statistics are used for system optimization and diagnostic
     *          reporting via telemetry and logging systems.
     * 
     * @note Called from one_second_loop() for periodic statistics collection
     * @see PerfInfo - Performance metrics collection framework
     * 
     * Source: /AntennaTracker/Tracker.cpp
     */
    void stats_update();

    // ========================================================================
    // GROUND CONTROL STATION COMMUNICATION - GCS_Mavlink.cpp
    // ========================================================================
    
    /**
     * @brief Transmits navigation controller status via MAVLink
     * @param chan MAVLink communication channel for transmission
     * 
     * @details Sends NAV_CONTROLLER_OUTPUT message containing current tracking
     *          status and navigation metrics to ground control station:
     *          - Current bearing and distance to target
     *          - Pitch and yaw tracking errors
     *          - Navigation controller performance metrics
     *          - Target acquisition and tracking status
     * 
     *          Enables real-time monitoring of tracking performance and
     *          system status via ground control station interface.
     * 
     * @note Called periodically based on telemetry stream configuration
     * @see GCS_MAVLINK_Tracker - MAVLink protocol implementation
     * @see nav_status - Navigation state data source
     * 
     * Source: /AntennaTracker/GCS_Mavlink.cpp
     */
    void send_nav_controller_output(mavlink_channel_t chan);

#if HAL_LOGGING_ENABLED
    // ========================================================================
    // DATA LOGGING SYSTEM INTEGRATION - AP_Vehicle overrides
    // ========================================================================
    
    /**
     * @brief Provides logging bitmask for data logging control
     * @return Reference to configured logging bitmask parameter
     * @details Overrides AP_Vehicle method to provide tracker-specific logging
     *          configuration. Controls which data types are logged based on
     *          user configuration and storage constraints.
     * @see g.log_bitmask - User-configurable logging enable/disable settings
     */
    const AP_Int32 &get_log_bitmask() override { return g.log_bitmask; }
    
    /**
     * @brief Provides log message structure definitions
     * @return Pointer to tracker-specific log structure table
     * @details Overrides AP_Vehicle method to provide tracker-specific log
     *          message formats for custom data logging requirements.
     * @see log_structure - Static log message definition table
     */
    const struct LogStructure *get_log_structures() const override {
        return log_structure;
    }
    
    /**
     * @brief Returns count of custom log message structures
     * @return Number of tracker-specific log message types
     * @details Overrides AP_Vehicle method to indicate size of custom
     *          log structure table for proper initialization.
     * 
     * Source: /AntennaTracker/Log.cpp
     */
    uint8_t get_num_log_structures() const override;

    // ========================================================================
    // DATA LOGGING OPERATIONS - Log.cpp
    // ========================================================================
    
    /**
     * @brief Logs current antenna attitude and tracking angles
     * 
     * @details Records current antenna orientation including:
     *          - Antenna yaw and pitch positions
     *          - Target bearing and elevation angles
     *          - Tracking error measurements
     *          - Servo command outputs
     * 
     *          Essential for tracking performance analysis and system tuning.
     * 
     * @note Logged at configured rate when MASK_LOG_ATTITUDE enabled
     * 
     * Source: /AntennaTracker/Log.cpp
     */
    void Log_Write_Attitude();
    
    /**
     * @brief Logs target vehicle barometric data
     * @param pressure Vehicle barometric pressure reading
     * @param altitude Vehicle barometric altitude measurement
     * 
     * @details Records vehicle altitude information for elevation tracking
     *          calculations and altitude difference analysis. Used for
     *          tracking accuracy validation and atmospheric modeling.
     * 
     * @note Data sourced from vehicle MAVLink telemetry
     * 
     * Source: /AntennaTracker/Log.cpp
     */
    void Log_Write_Vehicle_Baro(float pressure, float altitude);
    
    /**
     * @brief Logs target vehicle position and velocity data
     * @param lat Vehicle latitude in degrees * 1E7
     * @param lng Vehicle longitude in degrees * 1E7  
     * @param alt Vehicle altitude in meters * 100
     * @param vel Vehicle velocity vector in m/s
     * 
     * @details Records complete vehicle state information for tracking
     *          analysis including position accuracy, velocity estimation,
     *          and tracking lag measurements. Critical for system performance
     *          evaluation and algorithm optimization.
     * 
     * @note Primary data source for tracking performance analysis
     * 
     * Source: /AntennaTracker/Log.cpp
     */
    void Log_Write_Vehicle_Pos(int32_t lat,int32_t lng,int32_t alt, const Vector3f& vel);
    
    /**
     * @brief Logs system startup messages and configuration
     * 
     * @details Records system initialization data including:
     *          - Firmware version and build information
     *          - Hardware configuration and capabilities
     *          - Initial parameter settings
     *          - Startup sequence completion status
     * 
     *          Provides context for flight log analysis and system debugging.
     * 
     * @note Called once during system initialization
     * 
     * Source: /AntennaTracker/Log.cpp
     */
    void Log_Write_Vehicle_Startup_Messages();
#endif

    // ========================================================================
    // PARAMETER SYSTEM MANAGEMENT - Parameters.cpp
    // ========================================================================
    
    /**
     * @brief Loads all system parameters from persistent storage
     * 
     * @details Overrides AP_Vehicle method to perform tracker-specific parameter
     *          loading during system initialization. Handles parameter validation,
     *          migration between firmware versions, and default value assignment
     *          for missing parameters.
     * 
     *          Loading sequence:
     *          1. Reads parameters from EEPROM/flash storage
     *          2. Validates parameter ranges and consistency
     *          3. Applies parameter format migration if needed
     *          4. Sets defaults for missing or invalid parameters
     *          5. Logs parameter loading status and any errors
     * 
     * @note Called during init_ardupilot() system initialization
     * @warning Invalid parameters may be reset to safe defaults
     * @see Parameters.h - Complete parameter definitions
     * @see AP_Param - Core parameter system implementation
     * 
     * Source: /AntennaTracker/Parameters.cpp
     */
    void load_parameters(void) override;

    // ========================================================================
    // RADIO CONTROL INPUT PROCESSING - radio.cpp
    // ========================================================================
    
    /**
     * @brief Reads and processes radio control input channels
     * 
     * @details Processes RC input for manual antenna control and mode switching:
     *          - Reads yaw control input (typically channel 1)
     *          - Reads pitch control input (typically channel 2)
     *          - Processes mode switch commands
     *          - Applies RC input filtering and dead zones
     *          - Handles RC failsafe detection and response
     * 
     *          RC input processing includes:
     *          - Input validation and range checking
     *          - Control authority limiting for safety
     *          - Manual override detection and processing
     *          - Failsafe timeout monitoring
     * 
     * @note Scheduled at 50Hz for responsive manual control
     * @see RC_Channels_Tracker - Tracker-specific RC channel implementation
     * @see config.h - Default channel assignments (CH_YAW, CH_PITCH)
     * 
     * Source: /AntennaTracker/radio.cpp
     */
    void read_radio();

    // ========================================================================
    // SENSOR DATA PROCESSING - sensors.cpp
    // ========================================================================
    
    /**
     * @brief Updates Attitude and Heading Reference System (AHRS)
     * 
     * @details Processes inertial sensor data to maintain accurate attitude
     *          and heading estimates for the tracker platform:
     *          - Integrates accelerometer, gyroscope, and magnetometer data
     *          - Applies sensor fusion algorithms for stable attitude estimation
     *          - Compensates for platform vibration and magnetic interference
     *          - Provides attitude reference for antenna orientation calculations
     * 
     *          AHRS accuracy is critical for proper antenna pointing when
     *          tracker orientation differs from target bearing reference frame.
     * 
     * @note Scheduled at high rate (50-400Hz) for stability
     * @see AP_AHRS - Attitude and heading reference system implementation
     * @see update_compass() - Compass calibration and processing
     * 
     * Source: /AntennaTracker/sensors.cpp
     */
    void update_ahrs();
    
    /**
     * @brief Updates compass sensor data and calibration
     * 
     * @details Processes magnetometer data for heading reference:
     *          - Reads raw magnetometer measurements
     *          - Applies calibration corrections (offsets, scale factors)
     *          - Detects and compensates for magnetic interference
     *          - Provides heading reference for bearing calculations
     *          - Monitors compass health and consistency
     * 
     *          Accurate compass data is essential for precise bearing
     *          calculations to target vehicles. Poor calibration directly
     *          impacts tracking accuracy.
     * 
     * @note Requires proper compass calibration for accurate tracking
     * @warning Magnetic interference can severely degrade tracking accuracy
     * @see AP_Compass - Compass sensor driver and calibration
     * 
     * Source: /AntennaTracker/sensors.cpp
     */
    void update_compass(void);
    
    /**
     * @brief Updates GPS position and navigation data
     * 
     * @details Processes GPS receiver data for tracker position determination:
     *          - Reads GPS position, velocity, and timing data
     *          - Validates GPS signal quality and satellite count
     *          - Updates tracker location for tracking calculations
     *          - Monitors GPS health and accuracy metrics
     *          - Handles GPS failsafe conditions
     * 
     *          Accurate tracker position is required for precise bearing
     *          and elevation angle calculations. GPS accuracy directly
     *          affects tracking precision.
     * 
     * @note Minimum 6 satellites required for navigation use
     * @see AP_GPS - GPS receiver driver and processing
     * @see current_loc - Tracker position storage
     * 
     * Source: /AntennaTracker/sensors.cpp
     */
    void update_GPS(void);
    
    /**
     * @brief Handles battery failsafe conditions and emergency response
     * @param type_str Battery monitor type identifier
     * @param action Failsafe action code to execute
     * 
     * @details Processes critical battery conditions and executes appropriate
     *          emergency responses to prevent equipment damage:
     *          - Monitors battery voltage, current, and capacity
     *          - Triggers progressive failsafe actions as battery depletes
     *          - Disarms servos to prevent damage from unexpected shutdown
     *          - Logs failsafe events for post-analysis
     * 
     *          Failsafe action progression:
     *          1. Low battery warning (continue operation)
     *          2. Critical battery level (prepare for shutdown)
     *          3. Emergency level (immediate servo disarm)
     * 
     * @warning Critical battery conditions trigger immediate servo disarming
     * @note Callback registered with AP_BattMonitor during initialization
     * @see battery - Battery monitoring system configuration
     * @see disarm_servos() - Emergency servo disarming
     * 
     * Source: /AntennaTracker/sensors.cpp
     */
    void handle_battery_failsafe(const char* type_str, const int8_t action);

    // ========================================================================
    // SERVO CONTROL SYSTEM - servos.cpp
    // ========================================================================
    
    /**
     * @brief Initializes servo output channels and control parameters
     * 
     * @details Configures servo hardware and control parameters during system
     *          startup including:
     *          - Servo output channel assignments (yaw/pitch)
     *          - PWM range limits and trim positions
     *          - Servo type configuration (position/on-off/continuous rotation)
     *          - Output filters and rate limiting setup
     *          - Safety limits and range validation
     * 
     *          Proper servo initialization is critical for safe operation
     *          and prevents mechanical damage from incorrect settings.
     * 
     * @note Called during init_ardupilot() system initialization
     * @warning Incorrect servo limits can cause mechanical damage
     * @see prepare_servos() - Servo preparation and arming sequence
     * @see SRV_Channels - Generic servo channel implementation
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void init_servos();
    
    /**
     * @brief Updates pitch servo output based on tracking calculations
     * @param pitch Desired pitch angle in degrees
     * 
     * @details High-level pitch servo control dispatcher that selects appropriate
     *          control method based on configured servo type:
     *          - SERVO_TYPE_POSITION: Direct angle positioning
     *          - SERVO_TYPE_ONOFF: Binary up/down control
     *          - SERVO_TYPE_CR: Continuous rotation rate control
     * 
     *          Applies output filtering and rate limiting for smooth operation.
     * 
     * @note Called at 50Hz from tracking control loop
     * @see update_pitch_position_servo() - Position servo implementation
     * @see ServoType - Servo type enumeration definitions
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void update_pitch_servo(float pitch);
    
    /**
     * @brief Updates position-type pitch servo with direct angle control
     * 
     * @details Implements direct position control for standard servos:
     *          - Converts pitch angle to PWM output value
     *          - Applies configured servo limits and trimming
     *          - Includes safety range checking and limit enforcement
     *          - Uses filtered output to reduce mechanical stress
     * 
     *          Most common servo type providing precise angle positioning.
     * 
     * @note Requires properly calibrated servo limits for safe operation
     * @warning Mechanical limits must match parameter configuration
     * @see PITCH_MIN_DEFAULT, PITCH_MAX_DEFAULT - Default angle limits
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void update_pitch_position_servo(void);
    
    /**
     * @brief Updates on/off type pitch servo with binary control
     * @param pitch Desired pitch angle for comparison with current position
     * 
     * @details Implements binary up/down control for simple actuators:
     *          - Compares desired angle with current position
     *          - Outputs high/low PWM based on position error direction
     *          - Includes dead zone to prevent oscillation
     *          - Used with linear actuators or relay-controlled systems
     * 
     * @note const method as it doesn't modify internal servo state
     * @see ServoType::SERVO_TYPE_ONOFF - On/off servo type configuration
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void update_pitch_onoff_servo(float pitch) const;
    
    /**
     * @brief Updates continuous rotation pitch servo with rate control
     * @param pitch Desired pitch angle for rate calculation
     * 
     * @details Implements rate control for continuous rotation servos:
     *          - Calculates required rotation rate based on position error
     *          - Converts rate to PWM output (1500µs = stop, <1500 = CCW, >1500 = CW)
     *          - Includes proportional control for smooth approach
     *          - Used with continuous rotation servos or motor controllers
     * 
     * @see ServoType::SERVO_TYPE_CR - Continuous rotation servo configuration
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void update_pitch_cr_servo(float pitch);
    
    /**
     * @brief Updates yaw servo output based on tracking calculations
     * @param yaw Desired yaw angle in degrees
     * 
     * @details High-level yaw servo control dispatcher that selects appropriate
     *          control method based on configured servo type. Identical structure
     *          to pitch control but operates on horizontal axis.
     * 
     *          Handles yaw angle wrapping (0-360 degrees) and selects shortest
     *          rotation path for efficient movement.
     * 
     * @note Called at 50Hz from tracking control loop
     * @see update_yaw_position_servo() - Position servo implementation
     * @see YAW_RANGE_DEFAULT - Default yaw rotation limits
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void update_yaw_servo(float yaw);
    
    /**
     * @brief Updates position-type yaw servo with direct angle control
     * 
     * @details Implements direct position control for yaw axis servos.
     *          Handles yaw angle wrapping and rotation direction optimization
     *          to minimize servo movement and mechanical wear.
     * 
     *          Special considerations for yaw axis:
     *          - 360-degree rotation capability
     *          - Shortest path rotation selection
     *          - Continuous rotation vs. limited range handling
     * 
     * @note Yaw servo may support full 360-degree rotation
     * @see YAW_RANGE_DEFAULT - Configurable yaw rotation range
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void update_yaw_position_servo(void);
    
    /**
     * @brief Updates on/off type yaw servo with binary control  
     * @param yaw Desired yaw angle for comparison with current position
     * 
     * @details Implements binary left/right control for yaw axis actuators.
     *          Handles yaw angle wrapping and determines appropriate rotation
     *          direction for shortest path to target.
     * 
     * @note const method as it doesn't modify internal servo state
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void update_yaw_onoff_servo(float yaw) const;
    
    /**
     * @brief Updates continuous rotation yaw servo with rate control
     * @param yaw Desired yaw angle for rate calculation
     * 
     * @details Implements rate control for continuous rotation yaw servos.
     *          Calculates optimal rotation direction and rate considering
     *          yaw angle wrapping and shortest path selection.
     * 
     *          Handles 360-degree rotation with direction optimization
     *          to minimize rotation time and mechanical wear.
     * 
     * Source: /AntennaTracker/servos.cpp
     */
    void update_yaw_cr_servo(float yaw);

    // ========================================================================
    // SYSTEM INITIALIZATION AND MANAGEMENT - system.cpp
    // ========================================================================
    
    /**
     * @brief Primary system initialization method
     * 
     * @details Overrides AP_Vehicle method to perform complete tracker system
     *          initialization during startup. This is the main initialization
     *          sequence that prepares all subsystems for operation.
     * 
     *          Initialization sequence:
     *          1. Hardware abstraction layer setup
     *          2. Parameter system loading and validation
     *          3. Sensor initialization and calibration checks
     *          4. Communication system setup (MAVLink, telemetry)
     *          5. Servo system initialization and safety checks
     *          6. Navigation system preparation
     *          7. Scheduler task registration and startup
     * 
     * @note Called once during system boot after hardware initialization
     * @warning System unusable until initialization completes successfully
     * @see load_parameters() - Parameter loading phase
     * @see init_servos() - Servo system initialization
     * 
     * Source: /AntennaTracker/system.cpp
     */
    void init_ardupilot() override;
    
    /**
     * @brief Retrieves home location from persistent storage
     * @param[out] loc Reference to location structure for home position
     * @return true if valid home location retrieved, false otherwise
     * 
     * @details Reads stored home location from EEPROM including:
     *          - Home latitude and longitude coordinates
     *          - Home altitude reference
     *          - Validity flags and checksums
     * 
     *          Home location is used as reference point for relative
     *          positioning and return-to-home calculations.
     * 
     * @note Returns false if no valid home location stored
     * @see set_home_eeprom() - Complementary home location storage
     * 
     * Source: /AntennaTracker/system.cpp
     */
    bool get_home_eeprom(Location &loc) const;
    
    /**
     * @brief Stores home location to persistent storage
     * @param temp Location structure containing home position to store
     * @return true if successfully stored, false on storage failure
     * 
     * @details Saves home location to EEPROM with validation:
     *          - Validates location coordinates for reasonableness
     *          - Stores with checksum for integrity verification
     *          - Updates home location validity flags
     * 
     * @note WARN_IF_UNUSED attribute requires checking return value
     * @warning Storage failure may indicate EEPROM problems
     * @see get_home_eeprom() - Complementary home location retrieval
     * 
     * Source: /AntennaTracker/system.cpp
     */
    bool set_home_eeprom(const Location &temp) WARN_IF_UNUSED;
    
    /**
     * @brief Sets home location to current GPS position
     * @param lock Whether to lock home location against further changes
     * @return true if successfully set, false on failure
     * 
     * @details Overrides AP_Vehicle method to set tracker home location
     *          to current GPS position. Used during initialization or
     *          when manually commanded to update home reference.
     * 
     *          Requires valid GPS lock and reasonable position accuracy
     *          before accepting current location as home reference.
     * 
     * @note WARN_IF_UNUSED attribute requires checking return value
     * @warning Requires valid GPS fix for accurate home setting
     * @see current_loc - Current GPS position source
     * 
     * Source: /AntennaTracker/system.cpp
     */
    bool set_home_to_current_location(bool lock) override WARN_IF_UNUSED;
    
    /**
     * @brief Sets home location to specified position
     * @param temp Location structure containing desired home position
     * @param lock Whether to lock home location against further changes
     * @return true if successfully set, false on validation failure
     * 
     * @details Overrides AP_Vehicle method to set tracker home location
     *          to specified coordinates. Includes position validation
     *          and persistent storage with integrity checking.
     * 
     * @note WARN_IF_UNUSED attribute requires checking return value
     * @see set_home_eeprom() - Persistent storage implementation
     * 
     * Source: /AntennaTracker/system.cpp
     */
    bool set_home(const Location &temp, bool lock) override WARN_IF_UNUSED;
    
    /**
     * @brief Prepares servo outputs for arming sequence
     * 
     * @details Performs servo preparation tasks before arming:
     *          - Validates servo configuration and limits
     *          - Sets initial servo positions to safe values
     *          - Enables servo output channels
     *          - Initializes servo filters and control loops
     * 
     *          Critical safety step ensuring servos are properly
     *          configured before allowing active control.
     * 
     * @note Called before servo arming to ensure safe operation
     * @see init_servos() - Initial servo configuration
     * @see arm_servos() - Final arming step
     * 
     * Source: /AntennaTracker/system.cpp
     */
    void prepare_servos();
    
    /**
     * @brief Changes operational mode with object reference
     * @param newmode Reference to target mode object
     * @param reason Reason code for mode change (logging/debugging)
     * 
     * @details Performs mode transition with comprehensive state management:
     *          - Validates mode transition legality
     *          - Executes current mode exit procedures
     *          - Initializes new mode with current system state
     *          - Updates mode status indicators and logging
     *          - Notifies GCS of mode change
     * 
     * @see Mode - Base class for all tracking modes
     * @see ModeReason - Mode change reason enumeration
     * 
     * Source: /AntennaTracker/system.cpp
     */
    void set_mode(Mode &newmode, ModeReason reason);
    
    /**
     * @brief Changes operational mode using numeric identifier  
     * @param new_mode Numeric mode identifier from Mode::Number enumeration
     * @param reason Reason code for mode change
     * @return true if mode change successful, false if invalid mode
     * 
     * @details Overrides AP_Vehicle method to provide numeric mode change
     *          interface compatible with GCS commands and parameter system.
     *          Converts numeric identifier to mode object reference.
     * 
     * @see mode_from_mode_num() - Numeric to object conversion
     * @see Mode::Number - Mode enumeration definitions
     * 
     * Source: /AntennaTracker/system.cpp
     */
    bool set_mode(uint8_t new_mode, ModeReason reason) override;
    
    /**
     * @brief Returns current operational mode number
     * @return Current mode as numeric identifier
     * @details Overrides AP_Vehicle method to provide current mode
     *          information for telemetry and status reporting.
     * @see mode - Current mode object pointer
     */
    uint8_t get_mode() const override { return (uint8_t)mode->number(); }
    
    /**
     * @brief Determines if specific data should be logged
     * @param mask Logging mask bits to check against configuration
     * @return true if logging enabled for specified data types
     * 
     * @details Checks logging configuration to determine if specific
     *          data types should be recorded based on user settings
     *          and storage constraints.
     * 
     * @see g.log_bitmask - User-configurable logging enable settings
     * @see MASK_LOG_* - Logging mask bit definitions
     * 
     * Source: /AntennaTracker/system.cpp
     */
    bool should_log(uint32_t mask);
    
    /**
     * @brief Mission command start callback (not implemented for tracker)
     * @param cmd Mission command to process
     * @return false (mission commands not supported)
     * @details Placeholder callback for mission system integration.
     *          AntennaTracker does not support mission commands.
     * @note Always returns false - missions not applicable to tracker
     */
    bool start_command_callback(const AP_Mission::Mission_Command& cmd) { return false; }
    
    /**
     * @brief Mission exit callback (not implemented for tracker)
     * @details Placeholder callback for mission system integration.
     *          AntennaTracker does not use mission exit procedures.
     * @note Empty implementation - missions not applicable to tracker
     */
    void exit_mission_callback() { return; }
    
    /**
     * @brief Mission verification callback (not implemented for tracker)  
     * @param cmd Mission command to verify
     * @return false (mission commands not supported)
     * @details Placeholder callback for mission system integration.
     *          AntennaTracker does not support mission verification.
     * @note Always returns false - missions not applicable to tracker
     */
    bool verify_command_callback(const AP_Mission::Mission_Command& cmd) { return false; }

    // ========================================================================
    // VEHICLE TRACKING ALGORITHMS - tracking.cpp
    // ========================================================================
    
    /**
     * @brief Updates estimated vehicle position with predictive filtering
     * 
     * @details Calculates improved vehicle position estimate using:
     *          - Current vehicle position from GPS telemetry
     *          - Vehicle velocity vector for motion prediction
     *          - Predictive filtering to reduce tracking lag
     *          - Consistency checking with previous estimates
     * 
     *          Predictive estimation reduces tracking lag for fast-moving
     *          vehicles by anticipating future positions based on current
     *          velocity and acceleration patterns.
     * 
     * @note Updates vehicle.location_estimate with filtered position
     * @see vehicle - Vehicle state structure with position data
     * @see update_bearing_and_distance() - Uses estimated position
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    void update_vehicle_pos_estimate();
    
    /**
     * @brief Updates tracker GPS position and location reference
     * 
     * @details Maintains current tracker position from GPS data:
     *          - Reads GPS position updates
     *          - Validates GPS data quality and accuracy
     *          - Updates tracker location reference for calculations
     *          - Handles stationary vs. mobile tracker configurations
     * 
     *          Accurate tracker position is essential for precise bearing
     *          and elevation calculations to target vehicles.
     * 
     * @note Updates current_loc with validated GPS position
     * @see current_loc - Tracker position storage
     * @see stationary - Fixed vs. mobile tracker configuration
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    void update_tracker_position();
    
    /**
     * @brief Calculates bearing and distance to target vehicle
     * 
     * @details Performs core geometric calculations for antenna pointing:
     *          - Calculates horizontal bearing from tracker to vehicle
     *          - Computes straight-line distance to target
     *          - Determines elevation angle based on altitude difference
     *          - Updates navigation controller state with results
     * 
     *          These calculations form the foundation for all antenna
     *          pointing operations and tracking accuracy.
     * 
     * @note Updates nav_status with calculated bearing, distance, pitch
     * @see nav_status - Navigation calculation results storage
     * @see current_loc, vehicle.location - Position data sources
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    void update_bearing_and_distance();
    
    /**
     * @brief Main tracking control loop - coordinates all tracking operations
     * 
     * @details Master tracking function that orchestrates the complete
     *          tracking process:
     *          1. Updates vehicle position estimates
     *          2. Updates tracker position reference
     *          3. Calculates bearing and distance to target
     *          4. Computes antenna pointing angles
     *          5. Updates servo control outputs
     *          6. Monitors tracking performance and errors
     * 
     *          This is the primary tracking function called at 50Hz to
     *          maintain continuous antenna pointing toward target vehicle.
     * 
     * @note Scheduled at 50Hz via scheduler_tasks for smooth tracking
     * @see update_vehicle_pos_estimate() - Vehicle position processing
     * @see update_bearing_and_distance() - Geometric calculations
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    void update_tracking(void);
    
    /**
     * @brief Processes vehicle position updates from MAVLink telemetry
     * @param msg GLOBAL_POSITION_INT MAVLink message with vehicle position
     * 
     * @details Updates vehicle state from received telemetry:
     *          - Extracts position coordinates (lat, lon, alt)
     *          - Updates velocity vector information
     *          - Records telemetry timestamp for freshness tracking
     *          - Validates position data for reasonableness
     *          - Sets target acquisition flag when valid data received
     * 
     *          Primary data source for vehicle tracking operations.
     *          Data freshness is critical - stale data triggers failsafes.
     * 
     * @note Updates vehicle structure with telemetry data
     * @warning Stale telemetry (>5 seconds) triggers tracking failsafe
     * @see vehicle - Vehicle state storage structure
     * @see TRACKING_TIMEOUT_MS - Telemetry timeout threshold
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    void tracking_update_position(const mavlink_global_position_int_t &msg);
    
    /**
     * @brief Processes vehicle barometric pressure data from MAVLink
     * @param msg SCALED_PRESSURE MAVLink message with pressure data
     * 
     * @details Updates altitude references from vehicle barometric data:
     *          - Processes barometric pressure measurements
     *          - Calculates altitude difference between tracker and vehicle
     *          - Updates altitude calibration offset if needed
     *          - Logs barometric data for analysis
     * 
     *          Barometric altitude provides higher resolution altitude
     *          data compared to GPS, improving elevation tracking accuracy.
     * 
     * @see nav_status.alt_difference_baro - Barometric altitude difference
     * @see Log_Write_Vehicle_Baro() - Barometric data logging
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    void tracking_update_pressure(const mavlink_scaled_pressure_t &msg);
    
    /**
     * @brief Processes manual control inputs from MAVLink
     * @param msg MANUAL_CONTROL MAVLink message with control inputs
     * 
     * @details Handles external manual control commands:
     *          - Processes manual yaw/pitch control inputs
     *          - Validates control authority and limits
     *          - Updates manual control override flags
     *          - Integrates with existing RC control system
     * 
     *          Allows external systems to provide manual antenna control
     *          via MAVLink in addition to traditional RC input.
     * 
     * @see nav_status.manual_control_yaw - Manual yaw override flag
     * @see nav_status.manual_control_pitch - Manual pitch override flag
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    void tracking_manual_control(const mavlink_manual_control_t &msg);
    
    /**
     * @brief Updates armed/disarmed status indicators
     * 
     * @details Updates system status indicators based on current state:
     *          - Controls LED indicators for armed/disarmed status
     *          - Updates telemetry status flags
     *          - Provides visual feedback for system state
     *          - Monitors target acquisition and tracking status
     * 
     *          Status indicators help operators understand system state
     *          and tracking condition at a glance.
     * 
     * @note const method as it only updates display/telemetry
     * @see target_set - Target acquisition status flag
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    void update_armed_disarmed() const;
    
    /**
     * @brief Provides normalized pan/tilt values for external interfaces
     * @param[out] pan_norm Normalized pan angle (-1.0 to +1.0)
     * @param[out] tilt_norm Normalized tilt angle (-1.0 to +1.0)
     * @return true if valid normalized values available
     * 
     * @details Overrides AP_Vehicle method to provide normalized antenna
     *          position values for external systems:
     *          - Converts current antenna angles to normalized range
     *          - Accounts for configured servo limits and range
     *          - Provides standardized interface for external integration
     * 
     *          Normalized values enable external systems to understand
     *          antenna position independent of hardware configuration.
     * 
     * @note Values normalized to ±1.0 range based on configured limits
     * @see YAW_RANGE_DEFAULT, PITCH_MIN_DEFAULT, PITCH_MAX_DEFAULT
     * 
     * Source: /AntennaTracker/tracking.cpp
     */
    bool get_pan_tilt_norm(float &pan_norm, float &tilt_norm) const override;

    // ========================================================================
    // SAFETY AND MISSION SYSTEM INTEGRATION
    // ========================================================================
    
    /**
     * @brief Arming and disarming safety management system
     * @details Specialized arming system for antenna tracker operations
     *          providing comprehensive pre-arm safety checks:
     *          - GPS lock and position validity verification
     *          - Compass calibration and heading accuracy checks
     *          - Servo configuration and limit validation
     *          - Battery voltage and capacity monitoring
     *          - Communication link health assessment
     *          - Hardware integrity verification
     * 
     *          The arming system prevents unsafe operations by ensuring
     *          all critical systems are functioning correctly before
     *          allowing active antenna control.
     * 
     * @warning Servos remain disarmed until all safety checks pass
     * @see AP_Arming_Tracker - Tracker-specific arming implementation
     * @see arm_servos() - Final arming step after safety validation
     * @see disarm_servos() - Emergency disarming capability
     * 
     * Source: /AntennaTracker/AP_Arming_Tracker.cpp
     */
    AP_Arming_Tracker arming;

    /**
     * @brief Mission management system (limited functionality for tracker)
     * @details Mission system integration for AntennaTracker with callbacks:
     *          - start_command_callback: Mission command initiation (unused)
     *          - verify_command_callback: Mission progress verification (unused)
     *          - exit_mission_callback: Mission completion handling (unused)
     * 
     *          AntennaTracker does not typically use mission functionality
     *          as it operates in response to real-time vehicle telemetry
     *          rather than pre-programmed waypoint missions.
     * 
     * @note Mission commands not applicable to antenna tracking operations
     * @see AP_Mission - Core mission management system
     * @see start_command_callback() - Placeholder mission start handler
     * @see verify_command_callback() - Placeholder mission verification
     * @see exit_mission_callback() - Placeholder mission exit handler
     * 
     * Source: /libraries/AP_Mission/AP_Mission.cpp
     */
    AP_Mission mission{
            FUNCTOR_BIND_MEMBER(&Tracker::start_command_callback, bool, const AP_Mission::Mission_Command &),
            FUNCTOR_BIND_MEMBER(&Tracker::verify_command_callback, bool, const AP_Mission::Mission_Command &),
            FUNCTOR_BIND_MEMBER(&Tracker::exit_mission_callback, void)};
};

// ========================================================================
// GLOBAL SYSTEM INSTANCE
// ========================================================================

/**
 * @brief Global AntennaTracker system instance
 * @details Single global instance of the Tracker class providing system-wide
 *          access to antenna tracking functionality. This singleton pattern
 *          is used throughout the ArduPilot architecture for main vehicle
 *          classes.
 * 
 *          The global instance provides:
 *          - Centralized access to all tracking subsystems
 *          - Consistent state management across compilation units
 *          - Integration point for scheduler callbacks and interrupts
 *          - Standard ArduPilot architecture pattern implementation
 * 
 * @note Defined in Tracker.cpp - declaration only in header
 * @see Tracker - Main tracker class implementation
 * 
 * Usage example:
 * @code
 * // Access global tracker instance
 * tracker.arm_servos();
 * tracker.set_mode(tracker.mode_auto, ModeReason::GCS_COMMAND);
 * @endcode
 */
extern Tracker tracker;
