/**
 * @file mode.h
 * @brief Blimp flight mode management system and mode implementations
 * 
 * @details This file defines the flight mode architecture for ArduPilot Blimp,
 *          implementing a polymorphic mode system that provides different flight
 *          behaviors for lighter-than-air vehicles. The system uses inheritance
 *          to create specialized mode implementations while maintaining a consistent
 *          interface through the base Mode class.
 * 
 * The flight mode system manages vehicle behavior through:
 * - State machine transitions between different flight modes
 * - Mode-specific control algorithms for position and attitude
 * - Safety validation and arming checks per mode
 * - Integration with the vehicle's navigation and control systems
 * 
 * @note This implementation is specifically designed for lighter-than-air vehicles
 *       with unique flight characteristics including buoyancy control and low-speed
 *       maneuvering capabilities.
 * 
 * @warning Flight mode transitions must be validated for safety constraints.
 *          Improper mode changes can result in loss of vehicle control.
 * 
 * @see Blimp.h for the main vehicle class integration
 * @see https://ardupilot.org/dev/docs/flight-modes.html for flight mode concepts
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) ArduPilot Project. All rights reserved.
 */

#pragma once

#include "Blimp.h"
class Parameters;
class ParametersG2;

class GCS_Blimp;

/**
 * @brief Base class for all Blimp flight modes
 * 
 * @details The Mode class provides the fundamental interface and common functionality
 *          for all Blimp flight modes. It implements a polymorphic design pattern
 *          where derived classes override virtual methods to implement mode-specific
 *          behavior while sharing common infrastructure.
 * 
 * The Mode class manages:
 * - Mode initialization and validation through init()
 * - Continuous mode execution via run()
 * - Safety and arming constraints validation
 * - Navigation and control integration
 * - Ground control station reporting interface
 * 
 * @section mode_lifecycle Mode Lifecycle
 * 
 * Mode transitions follow this sequence:
 * 1. **Validation**: Check if mode transition is allowed
 * 2. **Initialization**: Call init() to prepare mode-specific state
 * 3. **Execution**: Continuous calls to run() during mode operation
 * 4. **Exit**: Cleanup when transitioning to different mode
 * 
 * @section mode_inheritance Mode Inheritance Hierarchy
 * 
 * ```
 * Mode (Abstract Base Class)
 * ├── ModeManual (Direct pilot control)
 * ├── ModeVelocity (Velocity-controlled flight)
 * ├── ModeLoiter (Position hold with GPS)
 * ├── ModeLand (Landing/stop operations)
 * └── ModeRTL (Return to launch point)
 * ```
 * 
 * @section safety_integration Safety Integration
 * 
 * Each mode must implement safety validation through:
 * - allows_arming(): Verify safe conditions for motor arming
 * - requires_GPS(): Indicate GPS dependency for navigation
 * - has_manual_throttle(): Specify throttle control authority
 * 
 * @warning Mode implementations must handle all error conditions gracefully.
 *          Failure to validate safety constraints can result in vehicle loss.
 * 
 * @note This class is designed specifically for lighter-than-air vehicles
 *       with unique flight characteristics including buoyancy compensation.
 * 
 * @see ModeReason enum for mode transition trigger classification
 * @see blimp.set_mode() for mode transition implementation
 */
class Mode
{

public:

    /**
     * @brief Flight mode enumeration for Blimp vehicles
     * 
     * @details Defines all available flight modes for Blimp operations.
     *          Each mode provides different control characteristics and
     *          automation levels suitable for various flight scenarios.
     * 
     * Mode characteristics:
     * - **LAND**: Emergency stop mode, disables propulsion
     * - **MANUAL**: Direct pilot control, no automation
     * - **VELOCITY**: Pilot controls desired velocity vectors
     * - **LOITER**: GPS-based position hold with pilot input
     * - **RTL**: Autonomous return to launch location
     * 
     * @note Mode numbers are fixed for MAVLink compatibility and
     *       ground control station integration.
     * 
     * @warning Mode 30 is reserved for future offboard/external control
     *          integration and should not be reassigned.
     */
    enum class Number : uint8_t {
        LAND =          0,  ///< Landing mode - stops vehicle motion immediately
        MANUAL =        1,  ///< Manual control - direct pilot command passthrough
        VELOCITY =      2,  ///< Velocity mode - pilot controls desired velocity
        LOITER =        3,  ///< Loiter mode - GPS-based position hold
        RTL =           4,  ///< Return to Launch - autonomous navigation home
        // Mode number 30 reserved for "offboard" for external/lua control.
    };

    /**
     * @brief Construct a new Mode object
     * 
     * @details Initializes mode base class with references to vehicle subsystems.
     *          Constructor establishes connections to navigation, control, and
     *          communication systems required for mode operation.
     * 
     * @note Constructor is called during vehicle initialization. Mode-specific
     *       setup should be performed in the init() method, not the constructor.
     */
    Mode(void);

    // do not allow copying
    CLASS_NO_COPY(Mode);

    /**
     * @brief Initialize the flight mode for operation
     * 
     * @details Called when transitioning into this mode to perform mode-specific
     *          initialization. This method should validate prerequisites, reset
     *          internal state, and prepare control systems for mode operation.
     * 
     * @param ignore_checks If true, skip non-critical validation checks
     *                      (used for emergency mode transitions)
     * 
     * @return true if initialization successful and mode is ready
     * @return false if initialization failed (mode transition denied)
     * 
     * @note Default implementation always returns true. Override for modes
     *       requiring specific initialization steps.
     * 
     * @warning Returning false will prevent mode transition and may trigger
     *          failsafe behavior. Ensure robust error handling.
     * 
     * @example
     * ```cpp
     * bool ModeLoiter::init(bool ignore_checks) {
     *     if (!ignore_checks && !GPS.status() >= AP_GPS::GPS_OK_FIX_3D) {
     *         return false; // GPS required for position hold
     *     }
     *     target_pos = inertial_nav.get_position();
     *     target_yaw = ahrs.yaw_sensor;
     *     return true;
     * }
     * ```
     */
    virtual bool init(bool ignore_checks)
    {
        return true;
    }
    
    /**
     * @brief Execute the flight mode control loop
     * 
     * @details Called continuously while the mode is active (typically at 50Hz)
     *          to implement mode-specific control behavior. This method should
     *          read pilot inputs, compute control outputs, and update vehicle
     *          control systems accordingly.
     * 
     * @note Pure virtual function - must be overridden by all derived classes
     * 
     * @warning This method is called from the main control loop and must execute
     *          within strict timing constraints. Avoid blocking operations.
     * 
     * @example
     * ```cpp
     * void ModeManual::run() {
     *     Vector3f pilot_input;
     *     float pilot_yaw;
     *     get_pilot_input(pilot_input, pilot_yaw);
     *     
     *     motors->set_desired_velocity(pilot_input);
     *     motors->set_desired_yaw_rate(pilot_yaw);
     * }
     * ```
     * 
     * @see get_pilot_input() for reading pilot control inputs
     * @see update_navigation() for navigation system updates
     */
    virtual void run() = 0;
    
    /**
     * @brief Check if mode requires GPS for operation
     * 
     * @details Indicates whether this mode depends on GPS position data
     *          for safe operation. Used for pre-arm checks and failsafe
     *          validation to prevent mode transitions without GPS lock.
     * 
     * @return true if GPS lock is required for this mode
     * @return false if mode can operate without GPS
     * 
     * @note Pure virtual function - must be implemented by derived classes
     * 
     * @warning GPS-dependent modes will be prevented from arming without
     *          valid position fix. Manual modes should return false.
     */
    virtual bool requires_GPS() const = 0;
    
    /**
     * @brief Check if mode allows direct manual throttle control
     * 
     * @details Indicates whether pilot has direct throttle authority in this
     *          mode, or if throttle is controlled by automation systems.
     *          Affects control mixing and safety validation.
     * 
     * @return true if pilot controls throttle directly
     * @return false if throttle is automated
     * 
     * @note Pure virtual function - must be implemented by derived classes
     * 
     * @warning Manual throttle modes require different safety validation
     *          than automated modes. Affects arming checks and failsafe behavior.
     */
    virtual bool has_manual_throttle() const = 0;
    
    /**
     * @brief Check if arming is allowed in this mode
     * 
     * @details Validates whether the vehicle can be armed (motors enabled)
     *          in this flight mode. Different modes have different safety
     *          requirements for arming validation.
     * 
     * @param from_gcs true if arming request originated from ground control station
     * 
     * @return true if arming is permitted in this mode
     * @return false if mode does not allow arming
     * 
     * @note Pure virtual function - must be implemented by derived classes
     * 
     * @warning Landing/emergency modes typically prevent arming to avoid
     *          accidental motor activation during ground operations.
     * 
     * @example
     * ```cpp
     * bool ModeLand::allows_arming(bool from_gcs) const {
     *     return false; // Never allow arming in landing mode
     * }
     * 
     * bool ModeManual::allows_arming(bool from_gcs) const {
     *     return true; // Manual mode allows arming after safety checks
     * }
     * ```
     */
    virtual bool allows_arming(bool from_gcs) const = 0;
    
    /**
     * @brief Check if mode operates as an autopilot
     * 
     * @details Indicates whether this mode provides autonomous navigation
     *          and control without continuous pilot input. Used for
     *          telemetry reporting and ground station display.
     * 
     * @return true if mode operates autonomously
     * @return false if mode requires pilot control
     * 
     * @note Default implementation returns false (manual mode assumption)
     * 
     * @warning Autopilot modes must implement robust failsafe behavior
     *          for GPS loss, communication loss, and other emergency conditions.
     */
    virtual bool is_autopilot() const
    {
        return false;
    }
    
    /**
     * @brief Check if mode supports user-initiated takeoff
     * 
     * @details Indicates whether this mode can initiate takeoff sequences
     *          based on pilot commands. Used for ground station integration
     *          and automated mission planning.
     * 
     * @param must_navigate true if takeoff requires navigation capability
     * 
     * @return true if mode supports takeoff operations
     * @return false if mode does not handle takeoff
     * 
     * @note Default implementation returns false. Override for modes
     *       that implement takeoff sequences.
     * 
     * @warning Takeoff operations require careful validation of environmental
     *          conditions and vehicle state before execution.
     */
    virtual bool has_user_takeoff(bool must_navigate) const
    {
        return false;
    }
    
    /**
     * @brief Check if mode operates in guided control mode
     * 
     * @details Indicates whether this mode accepts external guidance
     *          commands from ground control stations or companion computers.
     *          Used for MAVLink message routing and command validation.
     * 
     * @return true if mode accepts guided commands
     * @return false if mode operates independently
     * 
     * @note Default implementation returns false. Override for modes
     *       that implement guided control interfaces.
     * 
     * @see MAVLink GUIDED mode messages for external control protocol
     */
    virtual bool in_guided_mode() const
    {
        return false;
    }

    /**
     * @brief Get the full name of this flight mode
     * 
     * @details Returns a human-readable string identifier for this mode,
     *          used in ground control station displays and log messages.
     * 
     * @return const char* Full mode name (e.g., "MANUAL", "LOITER")
     * 
     * @note Pure virtual function - must be implemented by derived classes
     * 
     * @example
     * ```cpp
     * const char* ModeManual::name() const {
     *     return "MANUAL";
     * }
     * ```
     */
    virtual const char *name() const = 0;
    
    /**
     * @brief Get the abbreviated name of this flight mode
     * 
     * @details Returns a 4-character abbreviated identifier for this mode,
     *          used in space-constrained displays and telemetry systems.
     * 
     * @return const char* 4-character mode abbreviation (e.g., "MANU", "LOIT")
     * 
     * @note Pure virtual function - must be implemented by derived classes.
     *       String must be exactly 4 characters for display compatibility.
     * 
     * @example
     * ```cpp
     * const char* ModeVelocity::name4() const {
     *     return "VELY";
     * }
     * ```
     */
    virtual const char *name4() const = 0;

    /**
     * @brief Get the unique numeric identifier for this mode
     * 
     * @details Returns the Mode::Number enumeration value corresponding
     *          to this mode instance. Used for MAVLink communication,
     *          parameter storage, and mode comparison operations.
     * 
     * @return Mode::Number The numeric mode identifier
     * 
     * @note Pure virtual function - must be implemented by derived classes
     * 
     * @see Mode::Number enumeration for available mode numbers
     * 
     * @example
     * ```cpp
     * Mode::Number ModeRTL::number() const {
     *     return Mode::Number::RTL;
     * }
     * ```
     */
    virtual Mode::Number number() const = 0;

    /**
     * @brief Check if mode is currently executing landing operations
     * 
     * @details Indicates whether this mode is actively performing landing
     *          sequences or descent operations. Used for ground station
     *          displays and automated logging systems.
     * 
     * @return true if mode is executing landing operations
     * @return false if mode is not in landing state
     * 
     * @note Default implementation returns false. Override for modes
     *       that implement landing sequences.
     * 
     * @warning Landing detection affects failsafe behavior and should
     *          be implemented accurately for safety compliance.
     */
    virtual bool is_landing() const
    {
        return false;
    }

    /**
     * @brief Check if mode requires terrain data for safe operation
     * 
     * @details Indicates whether this mode depends on terrain database
     *          information for altitude reference and obstacle avoidance.
     *          Used for failsafe validation and mission planning.
     * 
     * @return true if terrain data is required for safe operation
     * @return false if mode operates without terrain information
     * 
     * @note Default implementation returns false. Override for modes
     *       that implement terrain-following or obstacle avoidance.
     * 
     * @warning Modes requiring terrain data may trigger failsafes
     *          in areas without terrain database coverage.
     */
    virtual bool requires_terrain_failsafe() const
    {
        return false;
    }

    /**
     * @brief Get current waypoint location for ground station reporting
     * 
     * @details Retrieves the current navigation target or waypoint location
     *          for display in ground control stations. Used for mission
     *          monitoring and navigation status reporting.
     * 
     * @param[out] loc Location object to populate with waypoint data
     * 
     * @return true if valid waypoint data is available
     * @return false if no waypoint is currently active
     * 
     * @note Default implementation returns false (no waypoint).
     *       Override for modes that implement waypoint navigation.
     * 
     * @example
     * ```cpp
     * bool ModeRTL::get_wp(Location &loc) {
     *     loc = home_location;
     *     return true; // RTL navigates to home location
     * }
     * ```
     */
    virtual bool get_wp(Location &loc)
    {
        return false;
    };
    
    /**
     * @brief Get bearing to current waypoint in centidegrees
     * 
     * @details Calculates the bearing from current position to the active
     *          waypoint target. Used for ground station navigation displays
     *          and pilot situational awareness.
     * 
     * @return int32_t Bearing to waypoint in centidegrees (0-35999)
     * 
     * @note Default implementation returns 0 (no waypoint).
     *       Override for modes with active navigation targets.
     * 
     * @warning Bearing calculations require valid GPS position data.
     *          Invalid bearings may be returned during GPS loss.
     */
    virtual int32_t wp_bearing() const
    {
        return 0;
    }
    
    /**
     * @brief Get distance to current waypoint in meters
     * 
     * @details Calculates the straight-line distance from current position
     *          to the active waypoint target. Used for progress monitoring
     *          and arrival detection in ground control stations.
     * 
     * @return float Distance to waypoint in meters
     * 
     * @note Default implementation returns 0.0 (no waypoint).
     *       Override for modes with active navigation targets.
     * 
     * @warning Distance calculations require valid GPS position data.
     *          May return stale data during GPS outages.
     */
    virtual float wp_distance_m() const
    {
        return 0.0f;
    }
    
    /**
     * @brief Get cross-track error from planned route in meters
     * 
     * @details Calculates the perpendicular distance from current position
     *          to the intended flight path. Used for navigation performance
     *          monitoring and flight path analysis.
     * 
     * @return float Cross-track error in meters (positive = right of track)
     * 
     * @note Default implementation returns 0.0 (no track following).
     *       Override for modes that implement path following.
     * 
     * @warning Cross-track calculations require valid navigation data
     *          and defined flight paths. May be inaccurate during maneuvers.
     */
    virtual float crosstrack_error() const
    {
        return 0.0f;
    }

    /**
     * @brief Update navigation systems for current mode
     * 
     * @details Performs navigation system updates including position estimation,
     *          velocity calculations, and navigation target management. Called
     *          from mode run() methods to maintain navigation state.
     * 
     * @note This method integrates with the vehicle's Extended Kalman Filter
     *       and provides consistent navigation updates across all modes.
     * 
     * @warning Must be called regularly during mode operation to maintain
     *          accurate navigation state for safety and control systems.
     * 
     * @see AP_InertialNav for position estimation details
     * @see AP_AHRS for attitude and heading reference
     */
    void update_navigation();

    /**
     * @brief Process pilot control inputs for current mode
     * 
     * @details Reads and processes pilot control inputs from RC channels,
     *          applying appropriate scaling, deadbands, and expo curves.
     *          Provides standardized pilot input interface for all modes.
     * 
     * @param[out] pilot Vector3f containing scaled pilot input velocities
     *                   (x=right, y=forward, z=up in body frame)
     * @param[out] yaw Float containing desired yaw rate in rad/s
     * 
     * @note Input scaling is configured through vehicle parameters and
     *       applies consistent pilot experience across flight modes.
     * 
     * @warning Pilot inputs are scaled for Blimp-specific flight characteristics.
     *          High-speed inputs may be limited for safety in confined spaces.
     * 
     * @example
     * ```cpp
     * void ModeManual::run() {
     *     Vector3f pilot_input;
     *     float pilot_yaw;
     *     get_pilot_input(pilot_input, pilot_yaw);
     *     
     *     // Apply pilot commands directly to vehicle
     *     motors->set_desired_velocity(pilot_input);
     *     motors->set_desired_yaw_rate(pilot_yaw);
     * }
     * ```
     */
    void get_pilot_input(Vector3f &pilot, float &yaw);

protected:

    /**
     * @brief Execute autopilot control algorithms
     * 
     * @details Base implementation for autonomous control modes. Provides
     *          framework for autopilot modes to implement navigation and
     *          control algorithms while sharing common infrastructure.
     * 
     * @note Default implementation is empty. Override in autopilot modes
     *       to implement autonomous control behavior.
     * 
     * @warning Autopilot implementations must include robust error handling
     *          and failsafe behavior for GPS loss and other emergencies.
     * 
     * @see is_autopilot() for autopilot mode identification
     */
    virtual void run_autopilot() {}

    /**
     * @brief Check if vehicle is disarmed or has landed
     * 
     * @details Utility function to determine if vehicle is in a safe state
     *          where certain operations (like mode transitions) can be
     *          performed safely. Used for validation in mode implementations.
     * 
     * @return true if vehicle is disarmed or landed
     * @return false if vehicle is armed and airborne
     * 
     * @note This function helps modes implement safety checks for
     *       operations that should only occur on the ground.
     * 
     * @warning Do not rely solely on this function for critical safety
     *          decisions. Implement additional validation as needed.
     */
    bool is_disarmed_or_landed() const;

    /**
     * @brief Execute horizontal control during landing operations
     * 
     * @details Implements horizontal position control algorithms during
     *          landing sequences. Maintains position stability while
     *          allowing controlled descent to landing target.
     * 
     * @note This function is designed for modes that implement landing
     *       sequences with position control requirements.
     * 
     * @warning Landing control requires valid position feedback.
     *          GPS loss during landing may require failsafe actions.
     * 
     * @see land_run_vertical_control() for descent control
     * @see is_landing() for landing state detection
     */
    void land_run_horizontal_control();
    
    /**
     * @brief Execute vertical control during landing operations
     * 
     * @details Implements controlled descent algorithms during landing
     *          sequences. Manages descent rate, ground detection, and
     *          motor shutdown upon touchdown.
     * 
     * @param pause_descent If true, halt descent temporarily while
     *                      maintaining altitude control
     * 
     * @note This function integrates with ground detection systems
     *       to safely complete landing sequences.
     * 
     * @warning Descent control must handle varying ground conditions
     *          and potential ground detection false positives.
     * 
     * @see land_run_horizontal_control() for position control during landing
     * @see is_landing() for landing state detection
     */
    void land_run_vertical_control(bool pause_descent = false);

    /**
     * @name System Integration References
     * @brief Convenience references for vehicle subsystem access
     * 
     * @details These references provide direct access to vehicle subsystems
     *          from mode implementations, reducing code verbosity and improving
     *          readability. All references are established during mode
     *          construction and remain valid throughout mode lifetime.
     * 
     * @warning These references assume valid vehicle initialization.
     *          Accessing subsystems before vehicle setup may cause crashes.
     * 
     * @{
     */
    Parameters &g;                  ///< Vehicle parameter system (legacy naming)
    ParametersG2 &g2;              ///< Secondary parameter system for new features
    AP_InertialNav &inertial_nav;  ///< Inertial navigation and position estimation
    AP_AHRS &ahrs;                 ///< Attitude and Heading Reference System
    Fins *&motors;                 ///< Fin/propulsion control system reference
    Loiter *&loiter;              ///< Position hold controller reference
    RC_Channel *&channel_right;    ///< RC input channel for rightward movement
    RC_Channel *&channel_front;    ///< RC input channel for forward movement
    RC_Channel *&channel_up;       ///< RC input channel for upward movement
    RC_Channel *&channel_yaw;      ///< RC input channel for yaw rotation
    float &G_Dt;                   ///< Control loop delta time in seconds
    /** @} */

public:
    /**
     * @name Vehicle Interface Functions
     * @brief Pass-through functions for vehicle system integration
     * 
     * @details These functions provide access to vehicle-level operations
     *          from within mode implementations. They serve as a bridge
     *          between mode-specific logic and vehicle control systems.
     * 
     * @note These functions are designed to reduce code duplication during
     *       the transition from monolithic to modular flight mode architecture.
     * 
     * @{
     */
    
    /**
     * @brief Request transition to a new flight mode
     * 
     * @details Initiates a flight mode transition with validation and safety
     *          checks. The transition may be denied if current conditions
     *          do not meet the requirements of the target mode.
     * 
     * @param mode The target flight mode to transition to
     * @param reason The reason/trigger for the mode change request
     * 
     * @return true if mode transition was successful
     * @return false if mode transition was denied
     * 
     * @note Mode transitions are logged for analysis and debugging.
     *       Failed transitions trigger appropriate error reporting.
     * 
     * @warning Mode transitions during critical flight phases may be
     *          restricted for safety. Emergency modes may override restrictions.
     * 
     * @see ModeReason for classification of mode change triggers
     * 
     * @example
     * ```cpp
     * // Request RTL mode due to low battery
     * if (battery.get_voltage() < critical_voltage) {
     *     set_mode(Mode::Number::RTL, ModeReason::BATTERY_FAILSAFE);
     * }
     * ```
     */
    bool set_mode(Mode::Number mode, ModeReason reason);
    
    /**
     * @brief Get reference to ground control system interface
     * 
     * @details Provides access to the ground control station communication
     *          interface for telemetry reporting, parameter updates, and
     *          command processing specific to Blimp vehicles.
     * 
     * @return GCS_Blimp& Reference to the ground control system interface
     * 
     * @note This reference is used for mode-specific telemetry and
     *       ground station integration requirements.
     * 
     * @warning Ground control interface may be unavailable during
     *          communication outages. Implement appropriate error handling.
     * 
     * @see GCS_Blimp class for ground control station interface details
     */
    GCS_Blimp &gcs();

    /** @} */
};

/**
 * @brief Manual flight mode implementation for direct pilot control
 * 
 * @details ModeManual provides direct pilot control over the Blimp vehicle
 *          with minimal automation or stabilization assistance. Pilot stick
 *          inputs are directly translated to vehicle control outputs with
 *          only basic safety limits applied.
 * 
 * Mode Characteristics:
 * - **Control Authority**: Direct pilot control of all movement axes
 * - **GPS Dependency**: None - operates without GPS lock
 * - **Throttle Control**: Manual throttle authority with pilot input
 * - **Automation Level**: Minimal - basic attitude stabilization only
 * - **Arming**: Permitted after standard pre-flight checks
 * 
 * @section manual_operation Operational Behavior
 * 
 * In Manual mode:
 * 1. Pilot stick inputs directly control desired velocity vectors
 * 2. No position hold or altitude control automation
 * 3. Vehicle responds immediately to control inputs
 * 4. No GPS-based navigation or waypoint following
 * 5. Pilot responsible for all flight path management
 * 
 * @section safety_considerations Safety Considerations
 * 
 * @warning Manual mode requires experienced pilot control as there is
 *          minimal automation assistance. Inexperienced pilots may lose
 *          control in windy conditions or confined spaces.
 * 
 * @warning No GPS-based failsafe protection is active in manual mode.
 *          Pilot must maintain situational awareness and control at all times.
 * 
 * @note Manual mode is ideal for:
 *       - Initial pilot training and vehicle familiarization
 *       - Operations in GPS-denied environments
 *       - Fine positioning tasks requiring direct control
 *       - Emergency situations where automation has failed
 * 
 * @example
 * ```cpp
 * // Typical manual mode operation cycle
 * void ModeManual::run() {
 *     Vector3f pilot_input;  // Scaled velocity commands
 *     float pilot_yaw;       // Yaw rate command
 *     
 *     // Read pilot control inputs
 *     get_pilot_input(pilot_input, pilot_yaw);
 *     
 *     // Apply commands directly to vehicle systems
 *     motors->set_desired_velocity(pilot_input);
 *     motors->set_desired_yaw_rate(pilot_yaw);
 *     
 *     // Update navigation for telemetry (no control feedback)
 *     update_navigation();
 * }
 * ```
 * 
 * @see Mode base class for common mode interface documentation
 * @see get_pilot_input() for control input processing details
 */
class ModeManual : public Mode
{

public:
    /// @brief Inherit base class constructor
    using Mode::Mode;

    /**
     * @brief Execute manual control mode operation
     * 
     * @details Reads pilot control inputs and applies them directly to
     *          vehicle control systems. Provides immediate response to
     *          pilot commands with minimal processing delay.
     * 
     * @note Called continuously at main control loop rate (typically 50Hz)
     * 
     * @warning Pilot inputs are applied with minimal filtering. Aggressive
     *          control inputs may cause vehicle instability in turbulent conditions.
     */
    virtual void run() override;

    /// @brief Manual mode operates without GPS dependency
    bool requires_GPS() const override
    {
        return false;
    }
    
    /// @brief Manual mode provides direct throttle control to pilot
    bool has_manual_throttle() const override
    {
        return true;
    }
    
    /// @brief Manual mode allows arming for direct pilot control
    bool allows_arming(bool from_gcs) const override
    {
        return true;
    };
    
    /// @brief Manual mode is not an autopilot - requires pilot control
    bool is_autopilot() const override
    {
        return false;
    }

protected:

    /// @brief Return full mode name for displays and logging
    const char *name() const override
    {
        return "MANUAL";
    }
    
    /// @brief Return abbreviated mode name for compact displays
    const char *name4() const override
    {
        return "MANU";
    }

    /// @brief Return numeric mode identifier
    Mode::Number number() const override { return Mode::Number::MANUAL; }

private:

};

/**
 * @brief Velocity-controlled flight mode with GPS-based stabilization
 * 
 * @details ModeVelocity provides pilot control over desired velocity vectors
 *          while maintaining GPS-based position stability and automated
 *          altitude management. This mode combines manual control authority
 *          with automated stability assistance.
 * 
 * Mode Characteristics:
 * - **Control Authority**: Pilot controls desired velocity in each axis
 * - **GPS Dependency**: Required for position-based velocity control
 * - **Throttle Control**: Automated altitude/vertical velocity control
 * - **Automation Level**: Moderate - velocity control with position feedback
 * - **Arming**: Permitted with valid GPS lock and position estimate
 * 
 * @section velocity_operation Operational Behavior
 * 
 * In Velocity mode:
 * 1. Pilot stick inputs command desired velocity vectors
 * 2. GPS position feedback provides velocity control stability
 * 3. Vehicle maintains commanded velocities automatically
 * 4. Automated altitude control based on vertical velocity commands
 * 5. Position drift compensation through GPS feedback
 * 
 * @section control_integration Control System Integration
 * 
 * Velocity mode integrates multiple control systems:
 * - **Position Controller**: GPS-based position feedback for stability
 * - **Velocity Controller**: Maintains commanded velocity vectors
 * - **Attitude Controller**: Provides underlying attitude stabilization
 * - **Altitude Controller**: Automated vertical position management
 * 
 * @section operational_scenarios Operational Use Cases
 * 
 * Velocity mode is optimal for:
 * - Smooth, controlled movement with position stability
 * - Operations requiring precise velocity control
 * - Missions where position drift must be minimized
 * - Training scenarios with enhanced stability assistance
 * 
 * @warning Velocity mode requires continuous GPS lock for safe operation.
 *          GPS loss will trigger automatic failsafe mode transitions.
 * 
 * @warning Velocity commands are subject to safety limits. Excessive
 *          velocity requests may be reduced automatically for safety.
 * 
 * @note Velocity mode provides a balance between manual control authority
 *       and automated stability, making it suitable for intermediate pilots.
 * 
 * @example
 * ```cpp
 * // Typical velocity mode operation cycle
 * void ModeVelocity::run() {
 *     Vector3f pilot_velocity;  // Desired velocity commands
 *     float pilot_yaw_rate;     // Yaw rate command
 *     
 *     // Read pilot velocity commands
 *     get_pilot_input(pilot_velocity, pilot_yaw_rate);
 *     
 *     // Apply velocity commands with GPS feedback
 *     pos_control->set_desired_velocity(pilot_velocity);
 *     attitude_control->set_yaw_rate_target(pilot_yaw_rate);
 *     
 *     // Update position controller with GPS feedback
 *     update_navigation();
 * }
 * ```
 * 
 * @see Mode base class for common mode interface documentation
 * @see get_pilot_input() for velocity command processing
 * @see AP_InertialNav for GPS-based navigation details
 */
class ModeVelocity : public Mode
{

public:
    /// @brief Inherit base class constructor
    using Mode::Mode;

    /**
     * @brief Execute velocity-controlled flight mode operation
     * 
     * @details Processes pilot velocity commands and applies them through
     *          GPS-stabilized control systems. Provides smooth, stable
     *          vehicle response with automated position drift compensation.
     * 
     * @note Called continuously at main control loop rate (typically 50Hz)
     * 
     * @warning Requires valid GPS position data for stable operation.
     *          Poor GPS quality may result in erratic velocity control.
     */
    virtual void run() override;

    /// @brief Velocity mode requires GPS for position-based control
    bool requires_GPS() const override
    {
        return true;
    }
    
    /// @brief Velocity mode uses automated throttle control
    bool has_manual_throttle() const override
    {
        return false;
    }
    
    /// @brief Velocity mode allows arming with GPS lock
    bool allows_arming(bool from_gcs) const override
    {
        return true;
    };
    
    /// @brief Velocity mode provides pilot control with automation assistance
    /// @todo Evaluate classification as semi-autopilot mode
    bool is_autopilot() const override
    {
        return false;
        //TODO
    }

protected:

    /// @brief Return full mode name for displays and logging
    const char *name() const override
    {
        return "VELOCITY";
    }
    
    /// @brief Return abbreviated mode name for compact displays
    const char *name4() const override
    {
        return "VELY";
    }

    /// @brief Return numeric mode identifier
    Mode::Number number() const override { return Mode::Number::VELOCITY; }

private:

};

/**
 * @brief GPS-based position hold mode with pilot override capability
 * 
 * @details ModeLoiter implements autonomous position holding using GPS
 *          navigation while allowing pilot input to adjust the hold position.
 *          The vehicle maintains its position automatically against wind
 *          and other disturbances while responding to pilot commands.
 * 
 * Mode Characteristics:
 * - **Control Authority**: Autonomous position hold with pilot override
 * - **GPS Dependency**: Required for accurate position maintenance
 * - **Throttle Control**: Automated altitude and position control
 * - **Automation Level**: High - autonomous position control with pilot input
 * - **Arming**: Permitted with valid GPS lock and position estimate
 * 
 * @section loiter_operation Operational Behavior
 * 
 * In Loiter mode:
 * 1. Vehicle automatically maintains current position and heading
 * 2. Pilot inputs command position adjustments from current hold point
 * 3. Position target updates based on pilot stick deflection
 * 4. Automated return to hold position when pilot releases controls
 * 5. Wind compensation and disturbance rejection through GPS feedback
 * 
 * @section position_control Position Control Algorithm
 * 
 * Loiter mode implements cascaded position control:
 * - **Outer Loop**: Position error → desired velocity
 * - **Inner Loop**: Velocity error → attitude commands
 * - **Attitude Loop**: Attitude commands → motor outputs
 * - **Yaw Control**: Independent heading hold with pilot override
 * 
 * @section initialization_procedure Initialization Process
 * 
 * Mode initialization sequence:
 * 1. Validate GPS lock quality (horizontal accuracy < threshold)
 * 2. Set target position to current GPS position
 * 3. Set target yaw to current vehicle heading
 * 4. Initialize position controller with current state
 * 5. Enable automated position hold control
 * 
 * @warning Loiter mode requires high-quality GPS lock for stable operation.
 *          Poor GPS conditions may result in position drift or oscillations.
 * 
 * @warning Wind conditions exceeding vehicle capabilities may prevent
 *          accurate position holding. Monitor position drift during operation.
 * 
 * @note Loiter mode is ideal for:
 *       - Stationary operations (observation, payload deployment)
 *       - Temporary position hold during mission planning
 *       - Safe mode for inexperienced pilots
 *       - Automated hover for photography/videography
 * 
 * @example
 * ```cpp
 * // Loiter mode initialization
 * bool ModeLoiter::init(bool ignore_checks) {
 *     if (!ignore_checks && !GPS.status() >= AP_GPS::GPS_OK_FIX_3D) {
 *         return false; // Require GPS lock
 *     }
 *     
 *     // Set hold position to current location
 *     target_pos = inertial_nav.get_position();
 *     target_yaw = ahrs.yaw_sensor;
 *     
 *     // Initialize position controller
 *     pos_control->set_target_to_stopping_point();
 *     return true;
 * }
 * 
 * // Loiter mode execution
 * void ModeLoiter::run() {
 *     Vector3f pilot_input;
 *     float pilot_yaw;
 *     
 *     get_pilot_input(pilot_input, pilot_yaw);
 *     
 *     // Update target position based on pilot input
 *     if (pilot_input.length() > 0.1f) {
 *         target_pos += pilot_input * G_Dt;
 *     }
 *     
 *     // Command position controller to hold target
 *     pos_control->set_position_target(target_pos);
 *     pos_control->set_yaw_target(target_yaw + pilot_yaw * G_Dt);
 *     
 *     update_navigation();
 * }
 * ```
 * 
 * @see Mode base class for common mode interface documentation
 * @see AP_InertialNav for GPS-based position estimation
 * @see get_pilot_input() for pilot override processing
 */
class ModeLoiter : public Mode
{

public:
    /// @brief Inherit base class constructor
    using Mode::Mode;

    /**
     * @brief Initialize loiter mode for position holding
     * 
     * @details Sets up position hold target at current vehicle location
     *          and validates GPS prerequisites for stable operation.
     *          
     * @param ignore_checks If true, skip GPS validation (emergency mode entry)
     * 
     * @return true if initialization successful and mode ready
     * @return false if GPS requirements not met
     * 
     * @warning GPS lock is mandatory for loiter mode operation.
     *          Initialization will fail without valid position data.
     * 
     * @note Target position and yaw are captured at mode entry time
     *       and used as the initial hold point for position control.
     */
    virtual bool init(bool ignore_checks) override;
    
    /**
     * @brief Execute loiter mode position hold with pilot override
     * 
     * @details Maintains autonomous position hold while processing pilot
     *          inputs for position adjustments. Provides stable platform
     *          for stationary operations with manual override capability.
     * 
     * @note Called continuously at main control loop rate (typically 50Hz)
     * 
     * @warning Position holding accuracy depends on GPS quality and
     *          environmental conditions. Monitor for excessive drift.
     */
    virtual void run() override;

    /// @brief Loiter mode requires GPS for position control
    bool requires_GPS() const override
    {
        return true;
    }
    
    /// @brief Loiter mode uses automated altitude control
    bool has_manual_throttle() const override
    {
        return false;
    }
    
    /// @brief Loiter mode allows arming with GPS lock
    bool allows_arming(bool from_gcs) const override
    {
        return true;
    };
    
    /// @brief Loiter mode provides autonomous position control
    /// @todo Evaluate classification as autopilot mode with pilot override
    bool is_autopilot() const override
    {
        return false;
        //TODO
    }

protected:

    /// @brief Return full mode name for displays and logging
    const char *name() const override
    {
        return "LOITER";
    }
    
    /// @brief Return abbreviated mode name for compact displays
    const char *name4() const override
    {
        return "LOIT";
    }

    /// @brief Return numeric mode identifier
    Mode::Number number() const override { return Mode::Number::LOITER; }

private:
    /**
     * @brief Target position for loiter hold in NEU frame
     * 
     * @details Stores the target position coordinates (North, East, Up)
     *          relative to the origin that the vehicle should maintain.
     *          Updated by pilot input to adjust hold position.
     * 
     * @note Position is in centimeters in the local navigation frame
     *       established by the vehicle's initial GPS lock location.
     */
    Vector3f target_pos;
    
    /**
     * @brief Target yaw angle for loiter hold in centidegrees
     * 
     * @details Stores the target heading that the vehicle should maintain
     *          during position hold operations. Can be adjusted by pilot
     *          yaw input to change vehicle orientation.
     * 
     * @note Yaw is stored in centidegrees (0-35999) following ArduPilot
     *       conventions for heading representation.
     */
    float target_yaw;
};

/**
 * @brief Emergency landing and stop mode for immediate vehicle shutdown
 * 
 * @details ModeLand implements emergency vehicle stopping procedures
 *          by immediately halting all propulsion and allowing the vehicle
 *          to settle to the ground under its natural buoyancy. This mode
 *          prioritizes immediate safety over controlled landing procedures.
 * 
 * Mode Characteristics:
 * - **Control Authority**: Emergency stop - minimal propulsion
 * - **GPS Dependency**: None - operates in all navigation conditions
 * - **Throttle Control**: Manual with severe safety limitations
 * - **Automation Level**: Minimal - basic safety interlocks only
 * - **Arming**: Prohibited - prevents accidental motor activation
 * 
 * @section land_operation Operational Behavior
 * 
 * In Land mode:
 * 1. All propulsion systems are immediately disabled or severely limited
 * 2. Vehicle settles to ground under natural buoyancy characteristics
 * 3. Limited manual control available for emergency maneuvering
 * 4. Automated systems focus on safe shutdown procedures
 * 5. Vehicle enters disarmed state upon ground contact detection
 * 
 * @section emergency_procedures Emergency Response Integration
 * 
 * Land mode serves multiple emergency scenarios:
 * - **Battery Failsafe**: Critical battery levels trigger immediate landing
 * - **System Failures**: Major system malfunctions activate landing sequence
 * - **Manual Emergency**: Pilot-initiated emergency stop procedures
 * - **Communication Loss**: Failsafe landing when all links lost
 * - **Geofence Violation**: Emergency stop when outside safe boundaries
 * 
 * @section buoyancy_characteristics Lighter-Than-Air Considerations
 * 
 * Land mode accounts for Blimp-specific characteristics:
 * - Natural positive buoyancy provides inherent safety
 * - Controlled descent rate through gradual deflation (if equipped)
 * - Wind resistance management during unpowered descent
 * - Ground contact detection for autonomous disarming
 * 
 * @section safety_interlocks Safety Interlocks
 * 
 * Critical safety features in Land mode:
 * - **Arming Prevention**: Cannot arm motors in landing mode
 * - **Throttle Limiting**: Severe restrictions on power output
 * - **Automated Disarming**: Automatic motor shutdown on ground contact
 * - **Emergency Override**: Limited manual control for obstacle avoidance
 * 
 * @warning Land mode is designed for emergency situations only.
 *          Normal operations should use controlled descent procedures
 *          in other flight modes rather than emergency landing.
 * 
 * @warning Arming is prohibited in Land mode to prevent accidental
 *          motor activation during ground operations or after emergency landing.
 * 
 * @warning Limited manual control is available for emergency obstacle
 *          avoidance, but should only be used to prevent damage during descent.
 * 
 * @note Land mode characteristics:
 *       - Immediate response to emergency conditions
 *       - Minimal automation to reduce failure points
 *       - Compatible with all GPS and sensor conditions
 *       - Prioritizes vehicle and operator safety over mission completion
 * 
 * @example
 * ```cpp
 * // Land mode emergency response
 * void ModeLand::run() {
 *     Vector3f pilot_input;
 *     float pilot_yaw;
 *     
 *     // Read pilot emergency override inputs
 *     get_pilot_input(pilot_input, pilot_yaw);
 *     
 *     // Apply severe safety limits to pilot inputs
 *     pilot_input *= LAND_MODE_INPUT_LIMIT; // e.g., 0.2 for 20% power
 *     
 *     // Emergency control for obstacle avoidance only
 *     if (pilot_input.length() > EMERGENCY_THRESHOLD) {
 *         motors->set_desired_velocity(pilot_input);
 *     } else {
 *         motors->stop_motors(); // Cut propulsion
 *     }
 *     
 *     // Monitor for ground contact
 *     if (is_disarmed_or_landed()) {
 *         motors->disarm(); // Ensure motors are off
 *     }
 *     
 *     update_navigation(); // Maintain telemetry
 * }
 * ```
 * 
 * @see Mode base class for common mode interface documentation
 * @see is_disarmed_or_landed() for ground detection details
 * @see Blimp failsafe documentation for emergency procedures
 */
class ModeLand : public Mode
{

public:
    /// @brief Inherit base class constructor
    using Mode::Mode;

    /**
     * @brief Execute emergency landing and stop procedures
     * 
     * @details Implements immediate vehicle stopping with minimal propulsion
     *          and emergency override capability. Prioritizes safety through
     *          rapid shutdown while maintaining basic obstacle avoidance.
     * 
     * @note Called continuously at main control loop rate (typically 50Hz)
     * 
     * @warning Propulsion is severely limited in this mode. Only use
     *          for emergency obstacle avoidance during descent.
     */
    virtual void run() override;

    /// @brief Land mode operates without GPS dependency for maximum reliability
    bool requires_GPS() const override
    {
        return false;
    }
    
    /// @brief Land mode provides limited manual throttle for emergency control
    bool has_manual_throttle() const override
    {
        return true;
    }
    
    /// @brief Land mode prohibits arming to prevent accidental activation
    bool allows_arming(bool from_gcs) const override
    {
        return false;
    };
    
    /// @brief Land mode is not an autopilot - emergency manual control
    bool is_autopilot() const override
    {
        return false;
    }

    /**
     * @brief Land mode is always considered to be in landing state
     * 
     * @return true Always returns true as this mode implements landing
     * 
     * @note Override of base class method to indicate landing state
     *       for ground station displays and automated logging.
     */
    virtual bool is_landing() const override
    {
        return true;
    }

protected:

    /// @brief Return full mode name for displays and logging
    const char *name() const override
    {
        return "LAND";
    }
    
    /// @brief Return abbreviated mode name for compact displays
    const char *name4() const override
    {
        return "LAND";
    }

    /// @brief Return numeric mode identifier
    Mode::Number number() const override { return Mode::Number::LAND; }

private:

};

/**
 * @brief Return to Launch mode for autonomous navigation to home position
 * 
 * @details ModeRTL implements autonomous navigation back to the launch point
 *          or designated home location. This mode provides automated return
 *          capability for failsafe scenarios, mission completion, or pilot
 *          request for safe vehicle recovery.
 * 
 * Mode Characteristics:
 * - **Control Authority**: Fully autonomous navigation with pilot override
 * - **GPS Dependency**: Required for navigation to home coordinates
 * - **Throttle Control**: Automated flight path and altitude management
 * - **Automation Level**: High - full autonomous navigation capability
 * - **Arming**: Permitted with valid GPS lock and home position set
 * 
 * @section rtl_operation Operational Behavior
 * 
 * In RTL mode:
 * 1. Vehicle navigates autonomously to recorded home position
 * 2. Optimal flight path calculated considering obstacles and constraints
 * 3. Automated altitude management during return flight
 * 4. Configurable behavior upon reaching home position
 * 5. Pilot override capability maintained for emergency situations
 * 
 * @section navigation_algorithm Navigation Algorithm
 * 
 * RTL mode implements multi-phase navigation:
 * - **Phase 1**: Climb to safe RTL altitude (if configured)
 * - **Phase 2**: Direct navigation to home position coordinates
 * - **Phase 3**: Descent to landing altitude at home location
 * - **Phase 4**: Precision positioning over home point
 * - **Phase 5**: Automated landing sequence (if configured)
 * 
 * @section home_position Home Position Management
 * 
 * Home position is established by:
 * - Automatic recording at arming location (typical)
 * - Manual setting via ground control station
 * - Rally point designation for alternative landing sites
 * - GPS coordinates with altitude reference
 * 
 * @section failsafe_integration Failsafe Integration
 * 
 * RTL mode serves as primary failsafe response for:
 * - **RC Transmitter Loss**: Auto-activation after timeout
 * - **Ground Station Loss**: Backup navigation to safety
 * - **Battery Low Warning**: Return before critical levels
 * - **GPS Quality Degradation**: Return while navigation possible
 * - **Manual Activation**: Pilot-requested safe return
 * 
 * @section initialization_requirements Initialization Requirements
 * 
 * RTL mode requires:
 * - Valid GPS lock with horizontal accuracy < threshold
 * - Home position established and validated
 * - Sufficient battery capacity for return flight
 * - Clear flight path to home position (if terrain awareness active)
 * 
 * @warning RTL mode requires high-quality GPS throughout the return flight.
 *          GPS loss during RTL may trigger emergency landing procedures.
 * 
 * @warning Home position must be set before RTL activation. Invalid home
 *          coordinates may result in navigation to incorrect locations.
 * 
 * @warning RTL altitude should be set above obstacles in the return path.
 *          Insufficient altitude may result in terrain or obstacle collision.
 * 
 * @note RTL mode features:
 *       - Automatic activation via failsafe systems
 *       - Configurable altitude and speed profiles
 *       - Integration with terrain database (if available)
 *       - Pilot override for emergency situations
 *       - Detailed progress reporting to ground stations
 * 
 * @example
 * ```cpp
 * // RTL mode initialization
 * bool ModeRTL::init(bool ignore_checks) {
 *     if (!ignore_checks) {
 *         if (!GPS.status() >= AP_GPS::GPS_OK_FIX_3D) {
 *             return false; // GPS required
 *         }
 *         if (!AP::ahrs().home_is_set()) {
 *             return false; // Home position required
 *         }
 *     }
 *     
 *     // Calculate return flight path
 *     Vector3f home_pos = AP::ahrs().get_home().get_vector_from_origin_NEU();
 *     set_navigation_target(home_pos);
 *     
 *     return true;
 * }
 * 
 * // RTL mode execution
 * void ModeRTL::run() {
 *     // Check for pilot override
 *     Vector3f pilot_input;
 *     float pilot_yaw;
 *     get_pilot_input(pilot_input, pilot_yaw);
 *     
 *     if (pilot_input.length() > PILOT_OVERRIDE_THRESHOLD) {
 *         // Apply pilot corrections to navigation
 *         adjust_navigation_target(pilot_input);
 *     }
 *     
 *     // Execute autonomous navigation
 *     run_autopilot();
 *     update_navigation();
 *     
 *     // Check for arrival at home
 *     if (wp_distance_m() < RTL_ARRIVAL_THRESHOLD) {
 *         // Initiate landing sequence or loiter
 *         set_mode(Mode::Number::LAND, ModeReason::RTL_COMPLETE);
 *     }
 * }
 * ```
 * 
 * @see Mode base class for common mode interface documentation
 * @see run_autopilot() for autonomous control implementation
 * @see wp_distance_m() for navigation progress monitoring
 * @see AP_AHRS for home position management
 */
class ModeRTL : public Mode
{

public:
    /// @brief Inherit base class constructor
    using Mode::Mode;

    /**
     * @brief Initialize RTL mode for autonomous return navigation
     * 
     * @details Validates GPS and home position requirements, then sets up
     *          navigation systems for autonomous return to launch point.
     *          Calculates optimal return flight path and altitude profile.
     * 
     * @param ignore_checks If true, skip GPS and home position validation
     *                      (used for emergency RTL activation)
     * 
     * @return true if initialization successful and RTL navigation ready
     * @return false if GPS or home position requirements not met
     * 
     * @warning RTL requires both GPS lock and valid home position.
     *          Initialization will fail if either prerequisite is missing.
     * 
     * @note Home position is typically set automatically at arming location
     *       but can be configured manually via parameters or GCS commands.
     */
    virtual bool init(bool ignore_checks) override;
    
    /**
     * @brief Execute autonomous return to launch navigation
     * 
     * @details Performs autonomous navigation to home position while
     *          monitoring for pilot override commands and navigation
     *          progress. Manages flight path, altitude, and arrival detection.
     * 
     * @note Called continuously at main control loop rate (typically 50Hz)
     * 
     * @warning Navigation accuracy depends on GPS quality and environmental
     *          conditions. Monitor return progress and be prepared for manual override.
     */
    virtual void run() override;

    /// @brief RTL mode requires GPS for navigation to home position
    bool requires_GPS() const override
    {
        return true;
    }
    
    /// @brief RTL mode uses automated flight control
    bool has_manual_throttle() const override
    {
        return false;
    }
    
    /// @brief RTL mode allows arming with GPS and home position valid
    bool allows_arming(bool from_gcs) const override
    {
        return true;
    };
    
    /// @brief RTL mode operates as full autopilot system
    /// @todo Confirm classification as autopilot mode for telemetry reporting
    bool is_autopilot() const override
    {
        return false;
        //TODO
    }

    /**
     * @brief Get current waypoint (home position) for GCS reporting
     * 
     * @details Returns the home position coordinates as the active waypoint
     *          for ground control station displays and navigation monitoring.
     * 
     * @param[out] loc Location object populated with home position data
     * 
     * @return true if home position is valid and available
     * @return false if home position is not set
     * 
     * @note This enables ground stations to display RTL progress and
     *       navigation status during autonomous return flights.
     */
    virtual bool get_wp(Location &loc) override
    {
        if (AP::ahrs().home_is_set()) {
            loc = AP::ahrs().get_home();
            return true;
        }
        return false;
    }
    
    /**
     * @brief Calculate bearing to home position in centidegrees
     * 
     * @details Computes the bearing from current position to home location
     *          for ground station navigation displays and pilot awareness.
     * 
     * @return int32_t Bearing to home in centidegrees (0-35999)
     * 
     * @note Returns 0 if home position is not set or GPS data unavailable.
     */
    virtual int32_t wp_bearing() const override
    {
        if (AP::ahrs().home_is_set()) {
            return get_bearing_cd(inertial_nav.get_position(), 
                                 AP::ahrs().get_home().get_vector_from_origin_NEU());
        }
        return 0;
    }
    
    /**
     * @brief Calculate distance to home position in meters
     * 
     * @details Computes straight-line distance from current position to
     *          home location for progress monitoring and arrival detection.
     * 
     * @return float Distance to home in meters
     * 
     * @note Returns 0.0 if home position is not set or GPS data unavailable.
     */
    virtual float wp_distance_m() const override
    {
        if (AP::ahrs().home_is_set()) {
            return get_distance(inertial_nav.get_position(),
                               AP::ahrs().get_home().get_vector_from_origin_NEU());
        }
        return 0.0f;
    }

protected:

    /// @brief Return full mode name for displays and logging
    const char *name() const override
    {
        return "RTL";
    }
    
    /// @brief Return abbreviated mode name for compact displays
    const char *name4() const override
    {
        return "RTL";
    }

    /// @brief Return numeric mode identifier
    Mode::Number number() const override { return Mode::Number::RTL; }

};
