/**
 * @file mode.h
 * @brief ArduPlane Flight Mode System
 * 
 * @details This header defines the comprehensive flight mode architecture for ArduPlane,
 *          providing a unified interface for all aircraft control modes including manual,
 *          stabilized, and autonomous flight operations. The system supports traditional
 *          fixed-wing aircraft as well as VTOL quadplane configurations.
 * 
 * @author ArduPilot Development Team
 * @date 2010-2024
 */

#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Common/Location.h>
#include <stdint.h>
#include <AP_Soaring/AP_Soaring.h>
#include <AP_ADSB/AP_ADSB.h>
#include <AP_Vehicle/ModeReason.h>
#include "quadplane.h"
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Mission/AP_Mission.h>
#include "config.h"
#include "pullup.h"
#include "systemid.h"

#ifndef AP_QUICKTUNE_ENABLED
#define AP_QUICKTUNE_ENABLED HAL_QUADPLANE_ENABLED
#endif

#ifndef MODE_AUTOLAND_ENABLED
#define MODE_AUTOLAND_ENABLED 1
#endif

#include <AP_Quicktune/AP_Quicktune.h>

// Forward declarations for quadplane control systems
class AC_PosControl;           ///< Position control system for VTOL operations
class AC_AttitudeControl_Multi; ///< Multi-rotor attitude control for quadplane modes
class AC_Loiter;              ///< Loiter navigation controller for VTOL hovering

/**
 * @class Mode
 * @brief Base class for all ArduPlane flight modes
 * 
 * @details The Mode class provides a unified interface and common functionality for all
 *          flight control modes in ArduPlane. It implements a polymorphic architecture
 *          where each specific flight mode inherits from this base class and implements
 *          mode-specific behaviors through virtual function overrides.
 * 
 *          The architecture supports:
 *          - Manual control modes (MANUAL, STABILIZE, ACRO)
 *          - Assisted flight modes (FLY_BY_WIRE_A/B, CRUISE, TRAINING)
 *          - Autonomous modes (AUTO, RTL, LOITER, GUIDED)
 *          - VTOL quadplane modes (QSTABILIZE, QHOVER, QLOITER, etc.)
 *          - Specialized modes (THERMAL, AUTOLAND, AUTOTUNE)
 * 
 * @note All flight modes must implement the pure virtual functions:
 *       - mode_number(): Returns unique mode identifier
 *       - name(): Returns human-readable mode name
 *       - name4(): Returns 4-character abbreviated name
 *       - update(): Performs mode-specific control updates
 * 
 * @warning Mode transitions must be validated through the vehicle's mode management
 *          system to ensure safe operation and proper state transitions.
 * 
 * @see Plane::set_mode() for mode transition management
 * @see ModeReason for mode change justification tracking
 */
class Mode
{
public:

    /* Do not allow copies */
    CLASS_NO_COPY(Mode);

    /**
     * @enum Number
     * @brief Flight mode identification numbers
     * 
     * @details Defines unique numeric identifiers for all supported flight modes.
     *          These numbers are used for:
     *          - MAVLink protocol mode reporting
     *          - Parameter storage and configuration
     *          - Ground control station communication
     *          - Mode switching and validation
     * 
     * @note Mode numbers should remain stable across firmware versions to maintain
     *       compatibility with ground control stations and mission files.
     * 
     * @warning Adding new modes requires coordination with MAVLink message definitions
     *          and ground control station software updates.
     */
    enum Number : uint8_t {
        MANUAL        = 0,  ///< Direct pilot control, no stabilization
        CIRCLE        = 1,  ///< Continuous circular flight pattern
        STABILIZE     = 2,  ///< Attitude stabilization with manual throttle
        TRAINING      = 3,  ///< Training mode with safe stick movements
        ACRO          = 4,  ///< Acrobatic mode for advanced maneuvers
        FLY_BY_WIRE_A = 5,  ///< Fly-by-wire with attitude stabilization
        FLY_BY_WIRE_B = 6,  ///< Fly-by-wire with altitude and speed control
        CRUISE        = 7,  ///< Cruise mode with heading and altitude hold
        AUTOTUNE      = 8,  ///< Automatic control system tuning
        AUTO          = 10, ///< Autonomous mission execution
        RTL           = 11, ///< Return to launch location
        LOITER        = 12, ///< Circular loiter at current location
        TAKEOFF       = 13, ///< Automated takeoff sequence
        AVOID_ADSB    = 14, ///< ADS-B collision avoidance mode
        GUIDED        = 15, ///< Ground control station guided flight
        INITIALISING  = 16, ///< System initialization mode
#if HAL_QUADPLANE_ENABLED
        QSTABILIZE    = 17, ///< VTOL stabilized hover mode
        QHOVER        = 18, ///< VTOL altitude-controlled hover
        QLOITER       = 19, ///< VTOL position-controlled loiter
        QLAND         = 20, ///< VTOL autonomous landing
        QRTL          = 21, ///< VTOL return to launch and land
#if QAUTOTUNE_ENABLED
        QAUTOTUNE     = 22, ///< VTOL automatic tuning mode
#endif
        QACRO         = 23, ///< VTOL acrobatic mode for advanced maneuvers
#endif
        THERMAL       = 24, ///< Thermal soaring mode for gliders
#if HAL_QUADPLANE_ENABLED
        LOITER_ALT_QLAND = 25, ///< Loiter until altitude then VTOL land
#endif
#if MODE_AUTOLAND_ENABLED
        AUTOLAND      = 26, ///< Automated landing approach and touchdown
#endif

    // Mode number 30 reserved for "offboard" for external/lua control.
    };

    /**
     * @brief Default constructor for Mode base class
     * 
     * @details Initializes common mode infrastructure and sets up references to
     *          shared systems including AHRS, quadplane controllers (if enabled),
     *          and other flight control subsystems.
     */
    Mode();

    /**
     * @brief Enter this flight mode
     * 
     * @details Performs mode entry validation and initialization. Calls the virtual
     *          _enter() method for mode-specific setup and handles common initialization
     *          tasks including controller resets and state machine setup.
     * 
     * @return true Always returns true - individual modes handle entry validation
     * 
     * @note Mode entry may still fail if _enter() returns false, but the framework
     *       will handle fallback to a safe mode automatically.
     * 
     * @see _enter() for mode-specific entry logic
     */
    bool enter();

    /**
     * @brief Exit this flight mode
     * 
     * @details Performs cleanup operations when leaving this mode, including
     *          calling the virtual _exit() method for mode-specific cleanup
     *          and resetting shared controller states.
     * 
     * @note This method is called automatically during mode transitions and
     *       should not be called directly by user code.
     * 
     * @see _exit() for mode-specific cleanup logic
     */
    void exit();

    /**
     * @brief Run mode-specific control loops
     * 
     * @details Executes the main control logic for this flight mode at the configured
     *          loop rate (typically 50Hz). Default implementation handles common
     *          control tasks, derived classes override for mode-specific behavior.
     * 
     * @note Called from the main flight control scheduler at regular intervals
     * @warning Must complete within allocated time slice to maintain real-time performance
     */
    virtual void run();

    /**
     * @brief Get unique mode identifier
     * 
     * @return Number Unique numeric identifier for this mode
     * 
     * @note Pure virtual function - must be implemented by all derived classes
     * @see Number enum for available mode identifiers
     */
    virtual Number mode_number() const = 0;

    /**
     * @brief Get human-readable mode name
     * 
     * @return const char* Full text name of this mode (e.g., "STABILIZE", "AUTO")
     * 
     * @note Pure virtual function - must be implemented by all derived classes
     * @note String should be null-terminated and persistent (typically string literal)
     */
    virtual const char *name() const = 0;

    /**
     * @brief Get abbreviated mode name
     * 
     * @return const char* Exactly 4-character abbreviated name for this mode
     * 
     * @details Used for compact display in ground control stations and OSD systems
     *          where space is limited. Must be exactly 4 characters.
     * 
     * @note Pure virtual function - must be implemented by all derived classes
     * @warning Must be exactly 4 characters for proper display formatting
     */
    virtual const char *name4() const = 0;

    /**
     * @brief Perform pre-arm safety checks for this mode
     * 
     * @param buflen Size of error message buffer
     * @param buffer Buffer for error message text if checks fail
     * 
     * @return true if all pre-arm checks pass for this mode
     * @return false if mode-specific checks fail (error message in buffer)
     * 
     * @details Validates that the aircraft is safe to arm in this specific mode.
     *          Calls mode-specific _pre_arm_checks() for additional validation.
     * 
     * @note Called as part of the comprehensive pre-arm check sequence
     * @see _pre_arm_checks() for mode-specific validation logic
     */
    bool pre_arm_checks(size_t buflen, char *buffer) const;

    /**
     * @brief Reset all flight control controllers
     * 
     * @details Resets rate controllers, attitude controllers, navigation systems,
     *          and TECS (Total Energy Control System) to prevent integration windup
     *          and ensure clean state when entering the mode.
     * 
     * @note Called automatically during mode entry and when needed for safety
     */
    void reset_controllers();

    //
    // Virtual interface methods that subclasses should override to implement mode-specific behavior
    //

    /**
     * @brief Update mode-specific control logic
     * 
     * @details Pure virtual method that implements the core control logic for each flight mode.
     *          Called at the main control loop rate (typically 50Hz) to process pilot inputs,
     *          update control targets, and execute mode-specific algorithms.
     * 
     * @note Pure virtual function - must be implemented by all derived classes
     * @note Implementation should be efficient to maintain real-time performance
     * 
     * @warning Must complete execution within the allocated time slice to prevent
     *          scheduler overruns and maintain flight safety
     * 
     * @see run() for the overall mode execution framework
     */
    virtual void update() = 0;

    /**
     * @brief Check if this is a VTOL (quadplane) mode
     * 
     * @return true if mode uses VTOL flight characteristics
     * @return false for traditional fixed-wing flight modes (default)
     * 
     * @details VTOL modes use multi-rotor flight dynamics with position and attitude
     *          control appropriate for hovering and vertical flight operations.
     * 
     * @note Only quadplane-enabled modes should return true
     * @see HAL_QUADPLANE_ENABLED for quadplane feature availability
     */
    virtual bool is_vtol_mode() const { return false; }

    /**
     * @brief Check if VTOL mode uses manual throttle control
     * 
     * @return true if pilot directly controls throttle in this VTOL mode
     * 
     * @details Some VTOL modes allow direct pilot throttle control while others
     *          use automated throttle management for altitude or position control.
     */
    virtual bool is_vtol_man_throttle() const;

    /**
     * @brief Check if this is a manual VTOL mode
     * 
     * @return true if mode provides manual control in VTOL configuration
     * @return false for automated VTOL modes (default)
     * 
     * @details Manual VTOL modes allow direct pilot control of attitude and position
     *          similar to traditional multirotor manual modes.
     */
    virtual bool is_vtol_man_mode() const { return false; }

    /**
     * @brief Check if this is a guided flight mode
     * 
     * @return true for GUIDED or AVOID_ADSB modes
     * @return false for all other modes (default)
     * 
     * @details Guided modes accept real-time navigation commands from ground control
     *          stations or companion computers for dynamic mission changes.
     */
    virtual bool is_guided_mode() const { return false; }

    /**
     * @brief Check if terrain following can be disabled in this mode
     * 
     * @return true if terrain following disable switch is effective
     * @return false if terrain following cannot be disabled (default)
     * 
     * @details Some modes allow pilot override of terrain following behavior
     *          through a configured switch for operational flexibility.
     */
    virtual bool allows_terrain_disable() const { return false; }

    /**
     * @brief Check if mode supports automatic thermal mode switching
     * 
     * @return true if mode can automatically switch to THERMAL mode
     * @return false if automatic thermal switching not supported (default)
     * 
     * @details Used by soaring-capable aircraft to automatically detect and
     *          exploit thermal updrafts for energy-efficient flight.
     * 
     * @see ModeThermal for thermal soaring implementation
     */
    virtual bool does_automatic_thermal_switch() const { return false; }

    /**
     * @brief Execute navigation logic for this mode
     * 
     * @details Virtual method for modes that perform autonomous navigation.
     *          Default implementation does nothing - override for modes that
     *          need waypoint navigation, path following, or position control.
     * 
     * @note Called from the main navigation update loop for applicable modes
     * @see does_auto_navigation() to indicate if mode requires navigation
     */
    virtual void navigate() { return; }

    /**
     * @brief Check if mode allows throttle nudging
     * 
     * @return true if pilot throttle input can modify automated throttle
     * @return false if throttle is fully automated (default)
     * 
     * @details Throttle nudging allows pilot override of automated throttle
     *          control in assisted flight modes, controlled by airspeed_nudge_cm parameter.
     * 
     * @note Provides manual throttle authority in normally automated modes
     */
    virtual bool allows_throttle_nudging() const { return false; }

    /**
     * @brief Check if mode performs automatic navigation
     * 
     * @return true if mode sets navigation destinations automatically
     * @return false if mode relies on pilot input for navigation (default)
     * 
     * @details Controls whether pilot stick inputs are ignored when STICK_MIXING=0.
     *          Autonomous modes typically return true to maintain precise navigation.
     * 
     * @see STICK_MIXING parameter for pilot input mixing behavior
     */
    virtual bool does_auto_navigation() const { return false; }

    /**
     * @brief Check if mode performs automatic throttle control
     * 
     * @return true if mode automatically manages throttle/airspeed
     * @return false if pilot controls throttle directly (default)
     * 
     * @details Determines whether TECS (Total Energy Control System) or similar
     *          automated throttle control is active in this mode.
     * 
     * @note Affects throttle mixing behavior and energy management
     * @see TECS for airspeed and altitude energy management
     */
    virtual bool does_auto_throttle() const { return false; }
    
    /**
     * @brief Check if mode supports autotuning via switch
     * 
     * @return true if autotune switch can activate tuning in this mode
     * @return false if autotuning not supported (default)
     * 
     * @details Allows modes other than AUTOTUNE to support automatic controller
     *          tuning when activated by pilot switch or ground command.
     * 
     * @note Different from AUTOTUNE mode which is dedicated to tuning
     * @see ModeAutoTune for dedicated automatic tuning mode
     */
    virtual bool mode_allows_autotuning() const { return false; }

    /**
     * @brief Update mode-specific target altitude profile
     * 
     * @details Virtual method for modes that need to modify altitude targets
     *          based on mode-specific logic such as terrain following, climb
     *          optimization, or energy management strategies.
     * 
     * @note Default implementation maintains current altitude target
     * @see TECS for altitude and airspeed energy management
     */
    virtual void update_target_altitude();

    /**
     * @brief Handle guided navigation request from ground control station
     * 
     * @param target_loc Target location to navigate to
     * 
     * @return true if guided request was accepted and processed
     * @return false if mode cannot handle guided requests (default)
     * 
     * @details Allows ground control stations to send real-time navigation
     *          commands to compatible modes. Only guided modes should return true.
     * 
     * @note Used for dynamic mission changes and real-time path adjustments
     * @see is_guided_mode() for modes that support guided operation
     */
    virtual bool handle_guided_request(Location target_loc) { return false; }

    /**
     * @brief Check if aircraft is currently in landing phase
     * 
     * @return true if mode is actively performing landing operations
     * @return false if not landing (default)
     * 
     * @details Used to trigger landing-specific behaviors such as flare control,
     *          reduced wind compensation, and approach speed management.
     * 
     * @note Important for safety systems and landing detection
     * @see is_taking_off() for complementary takeoff detection
     */
    virtual bool is_landing() const { return false; }

    /**
     * @brief Check if aircraft is currently taking off
     * 
     * @return true if mode is actively performing takeoff operations
     * 
     * @details Identifies when aircraft is in takeoff phase for appropriate
     *          control law selection, reduced stall protection, and climb optimization.
     * 
     * @note Affects control system behavior during critical takeoff phase
     * @see is_landing() for complementary landing detection
     */
    virtual bool is_taking_off() const;

    /**
     * @brief Check if throttle minimum/maximum limits should be enforced
     * 
     * @return true if standard throttle limits apply to this mode
     * 
     * @details Some modes may need to override normal throttle limits for
     *          special operations like emergency situations or specific maneuvers.
     * 
     * @note Affects throttle servo output range and safety limits
     * @see THR_MIN, THR_MAX parameters for throttle limit configuration
     */
    virtual bool use_throttle_limits() const;

    /**
     * @brief Check if battery voltage compensation should be applied
     * 
     * @return true if throttle should be compensated for battery voltage
     * 
     * @details Battery voltage compensation maintains consistent power output
     *          as battery voltage drops during flight, important for maintaining
     *          performance throughout the flight.
     * 
     * @note Critical for consistent flight characteristics across battery discharge
     * @see BATT_* parameters for battery monitoring configuration
     */
    virtual bool use_battery_compensation() const;
 
#if MODE_AUTOLAND_ENABLED   
    /**
     * @brief Check if mode allows autoland direction capture on first takeoff
     * 
     * @return true if takeoff direction can be captured for autoland
     * @return false if direction capture not supported (default)
     * 
     * @details Some modes can automatically determine the optimal landing direction
     *          based on the takeoff heading when first armed, providing consistent
     *          approach paths for automated landing operations.
     * 
     * @note Only applicable when AUTOLAND mode is compiled and enabled
     * @see ModeAutoLand for automated landing implementation
     */
    virtual bool allows_autoland_direction_capture() const { return false; }
#endif

#if AP_QUICKTUNE_ENABLED
    /**
     * @brief Check if mode supports VTOL quicktune functionality
     * 
     * @return true if mode can use quicktune for rapid parameter optimization
     * @return false if quicktune not supported (default)
     * 
     * @details Quicktune provides rapid controller parameter optimization for
     *          VTOL modes, allowing fast setup of attitude and position controllers.
     * 
     * @note Only available for quadplane-enabled builds
     * @see AP_Quicktune for rapid parameter tuning implementation
     */
    virtual bool supports_quicktune() const { return false; }
#endif

#if AP_PLANE_SYSTEMID_ENABLED
    /**
     * @brief Check if mode supports system identification
     * 
     * @return true if mode can perform system identification sweeps
     * @return false if system ID not supported (default)
     * 
     * @details System identification generates controlled inputs to characterize
     *          aircraft dynamics for improved controller design and validation.
     * 
     * @note Requires careful consideration of flight safety during ID maneuvers
     * @see SystemID for system identification implementation
     */
    virtual bool supports_systemid() const { return false; }
#endif
    
protected:

    /**
     * @brief Mode-specific entry validation and initialization
     * 
     * @return true if mode entry should succeed
     * @return false if mode entry should be rejected (default allows entry)
     * 
     * @details Virtual method for derived classes to implement mode-specific
     *          entry checks and initialization. Called by the public enter() method
     *          to validate that the mode can be safely entered.
     * 
     * @note Should perform rapid validation - complex initialization should be
     *       deferred to avoid blocking mode transitions
     * 
     * @warning If this returns false, the mode switch will be rejected and the
     *          vehicle will remain in its current mode or switch to a safe fallback
     */
    virtual bool _enter() { return true; }

    /**
     * @brief Mode-specific cleanup when exiting
     * 
     * @details Virtual method for derived classes to perform cleanup operations
     *          when leaving the mode. Called by the public exit() method before
     *          switching to a new mode.
     * 
     * @note Should complete quickly to avoid delaying mode transitions
     * @note Default implementation does nothing - override as needed
     */
    virtual void _exit() { return; }

    /**
     * @brief Mode-specific pre-arm safety checks
     * 
     * @param buflen Size of error message buffer
     * @param buffer Buffer for error message if checks fail
     * 
     * @return true if mode-specific pre-arm checks pass
     * @return false if checks fail (error message written to buffer)
     * 
     * @details Virtual method for derived classes to implement additional
     *          safety validation beyond the standard pre-arm checks.
     * 
     * @note Called as part of the comprehensive pre-arm check sequence
     * @see pre_arm_checks() for the public interface
     */
    virtual bool _pre_arm_checks(size_t buflen, char *buffer) const;

    /**
     * @brief Output rudder and steering commands simultaneously
     * 
     * @param val Control value to output (-1.0 to +1.0)
     * 
     * @details Helper function that outputs the same control value to both
     *          rudder and steering servo functions, useful for modes that
     *          need coordinated ground and air steering control.
     * 
     * @note Used for aircraft that have both air rudder and ground steering
     * @see SRV_Channels for servo output management
     */
    void output_rudder_and_steering(float val);

    /**
     * @brief Output pilot-controlled throttle
     * 
     * @details Helper function for outputting direct pilot throttle control
     *          in stabilized modes that don't use automated throttle management.
     *          Handles throttle scaling and applies appropriate limits.
     * 
     * @note Used by manual and semi-manual flight modes
     * @see output_throttle() for automated throttle control
     */
    void output_pilot_throttle();

    /**
     * @brief Unused integer for constructor initialization list management
     * 
     * @details Helper member to make the constructor initialization list more
     *          manageable across different build configurations and optional features.
     * 
     * @note Internal implementation detail - not used for flight control
     */
    uint8_t unused_integer;

#if HAL_QUADPLANE_ENABLED
    /**
     * @name Quadplane Control System References
     * @brief References to quadplane subsystems for VTOL mode implementations
     * 
     * @details These references provide convenient access to quadplane control
     *          systems for modes that implement VTOL functionality. Only available
     *          when quadplane support is compiled into the firmware.
     * 
     * @note All references are initialized in the Mode constructor and remain
     *       valid throughout the mode's lifetime
     * 
     * @see QuadPlane class for main VTOL control coordination
     * @{
     */
    
    /// Reference to VTOL position control system for waypoint navigation and loiter
    AC_PosControl*& pos_control;
    
    /// Reference to multi-rotor attitude control for stabilization and rate control
    AC_AttitudeControl_Multi*& attitude_control;
    
    /// Reference to loiter navigation controller for position holding
    AC_Loiter*& loiter_nav;
    
    /// Reference to main quadplane control coordinator
    QuadPlane& quadplane;
    
    /// Reference to position control state machine for mode coordination
    QuadPlane::PosControlState &poscontrol;
    
    /** @} */ // end of Quadplane Control System References
#endif

    /**
     * @brief Reference to Attitude and Heading Reference System
     * 
     * @details Provides access to aircraft attitude, heading, and navigation state
     *          estimation. Used by all flight modes for orientation information
     *          and navigation calculations.
     * 
     * @note Critical system reference - always available regardless of build configuration
     * @see AP_AHRS for attitude estimation and navigation reference
     */
    AP_AHRS& ahrs;
};


/**
 * @class ModeAcro
 * @brief Acrobatic flight mode for advanced aerobatic maneuvers
 * 
 * @details ACRO mode provides direct attitude rate control for performing aerobatic
 *          maneuvers and advanced flight techniques. Unlike stabilized modes, ACRO
 *          mode allows unlimited attitude angles and provides rate-based control
 *          similar to racing multirotor aircraft.
 * 
 *          Key characteristics:
 *          - Direct attitude rate control from pilot inputs
 *          - No attitude angle limitations (can fly inverted, loops, rolls)
 *          - Quaternion-based attitude representation for singularity-free control
 *          - Support for attitude locking when sticks are centered
 *          - Manual throttle control (no auto-throttle)
 * 
 * @note Requires experienced pilot skills - inappropriate for inexperienced operators
 * @warning No attitude limits - aircraft can enter unusual attitudes or stalls
 * 
 * @see ModeQAcro for VTOL acrobatic mode equivalent
 * @see stabilize() for attitude stabilization implementation
 */
class ModeAcro : public Mode
{
friend class ModeQAcro; ///< Allow VTOL acro mode access to shared functionality

public:

    /// @brief Return unique mode identifier
    Mode::Number mode_number() const override { return Mode::Number::ACRO; }
    
    /// @brief Return human-readable mode name
    const char *name() const override { return "ACRO"; }
    
    /// @brief Return 4-character abbreviated name
    const char *name4() const override { return "ACRO"; }

    /**
     * @brief Update ACRO mode control logic
     * 
     * @details Processes pilot inputs to generate attitude rate commands and manages
     *          attitude locking behavior when sticks are centered. Implements smooth
     *          transitions between rate control and attitude hold.
     */
    void update() override;

    /**
     * @brief Execute ACRO mode control loop
     * 
     * @details Runs the attitude stabilization system with ACRO-specific parameters
     *          and handles pilot throttle output for manual power management.
     */
    void run() override;

    /**
     * @brief Stabilize aircraft attitude using Euler angle representation
     * 
     * @details Traditional attitude stabilization using roll, pitch, and yaw angles.
     *          Provides attitude control with gimbal lock protection for normal flight.
     * 
     * @note Used when quaternion attitude representation is not enabled
     * @see stabilize_quaternion() for singularity-free attitude control
     */
    void stabilize();

    /**
     * @brief Stabilize aircraft attitude using quaternion representation
     * 
     * @details Advanced attitude stabilization using quaternions to avoid gimbal lock
     *          and provide smooth control through all aircraft orientations. Essential
     *          for aerobatic flight involving extreme attitudes.
     * 
     * @note Preferred method for acrobatic flight - no singularities at 90° pitch
     * @see stabilize() for traditional Euler angle control
     */
    void stabilize_quaternion();

#if MODE_AUTOLAND_ENABLED   
    /**
     * @brief Check if autoland direction capture is supported
     * 
     * @return true - ACRO mode supports autoland direction capture
     * 
     * @details ACRO mode allows the autoland system to capture takeoff direction
     *          for consistent automated landing approaches.
     */
    bool allows_autoland_direction_capture() const override { return true; }
#endif

protected:

    /**
     * @struct acro_state
     * @brief Internal state for ACRO mode attitude control
     * 
     * @details Maintains attitude locking state and pilot input tracking for
     *          smooth transitions between rate control and attitude hold behavior.
     *          Uses quaternion representation for singularity-free attitude tracking.
     */
    struct {
        bool locked_roll;        ///< True when roll attitude is locked (stick centered)
        bool locked_pitch;       ///< True when pitch attitude is locked (stick centered)
        float locked_roll_err;   ///< Roll error when attitude lock engaged
        int32_t locked_pitch_cd; ///< Locked pitch attitude in centidegrees
        Quaternion q;            ///< Target attitude quaternion for smooth control
        bool roll_active_last;   ///< Previous roll stick activity state
        bool pitch_active_last;  ///< Previous pitch stick activity state  
        bool yaw_active_last;    ///< Previous yaw stick activity state
    } acro_state;

    /**
     * @brief ACRO mode entry validation
     * 
     * @return true if ACRO mode entry is allowed
     * 
     * @details Performs safety checks specific to acrobatic flight mode and
     *          initializes attitude locking state for safe mode entry.
     */
    bool _enter() override;
};

/**
 * @class ModeAuto
 * @brief Autonomous mission execution mode
 * 
 * @details AUTO mode provides fully autonomous flight based on pre-programmed missions
 *          containing waypoints, conditional commands, and complex flight patterns.
 *          This mode handles:
 * 
 *          Mission Capabilities:
 *          - Waypoint navigation with altitude and speed control
 *          - Takeoff and landing sequences
 *          - Conditional logic and branching
 *          - Payload operations (camera, servo, relay control)
 *          - Loiter patterns and complex flight paths
 *          - Integration with terrain following and obstacle avoidance
 * 
 *          Advanced Features:
 *          - Automatic thermal detection and exploitation (gliders)
 *          - Glider pullup maneuvers for energy management
 *          - Navigation delays and timing control
 *          - Altitude waiting with servo wiggling
 *          - Support for autotuning during flight
 * 
 * @note Requires valid mission uploaded to vehicle before mode can be engaged
 * @note Supports both traditional fixed-wing and VTOL quadplane missions
 * 
 * @see AP_Mission for mission command processing
 * @see ModeGuided for real-time autonomous control
 * @see does_auto_navigation() and does_auto_throttle() for automation characteristics
 */
class ModeAuto : public Mode
{
public:
    friend class Plane; ///< Allow main Plane class access to internal state

    /// @brief Return unique mode identifier
    Number mode_number() const override { return Number::AUTO; }
    
    /// @brief Return human-readable mode name
    const char *name() const override { return "AUTO"; }
    
    /// @brief Return 4-character abbreviated name
    const char *name4() const override { return "AUTO"; }

    /**
     * @brief Check if automatic thermal switching is supported
     * 
     * @return true - AUTO mode supports automatic thermal detection
     * 
     * @details AUTO mode can automatically detect thermal updrafts and switch
     *          to THERMAL mode for energy-efficient soaring flight when conditions
     *          are favorable and aircraft is equipped with soaring capability.
     */
    bool does_automatic_thermal_switch() const override { return true; }

    /**
     * @brief Update autonomous mission control logic
     * 
     * @details Processes current mission commands, manages mission progression,
     *          handles conditional logic, and coordinates with navigation systems
     *          for precise autonomous flight control.
     */
    void update() override;

    /**
     * @brief Execute autonomous navigation commands
     * 
     * @details Implements mission-based navigation including waypoint following,
     *          altitude control, speed management, and complex flight patterns
     *          as defined by the uploaded mission plan.
     */
    void navigate() override;

    /**
     * @brief Check if throttle nudging is allowed
     * 
     * @return true - AUTO mode allows pilot throttle override
     * 
     * @details Pilot can provide throttle input to modify automated throttle
     *          control for energy management or emergency situations while
     *          maintaining autonomous navigation.
     */
    bool allows_throttle_nudging() const override { return true; }

    /**
     * @brief Check if mode performs automatic navigation
     * 
     * @return true when mission is active and providing navigation commands
     * 
     * @details Returns true when a valid mission is loaded and active,
     *          indicating that the mode is providing navigation targets
     *          automatically rather than relying on pilot input.
     */
    bool does_auto_navigation() const override;

    /**
     * @brief Check if mode performs automatic throttle control
     * 
     * @return true when mission provides automated throttle/airspeed control
     * 
     * @details Returns true when the current mission commands include automated
     *          throttle management through TECS or similar energy control systems.
     */
    bool does_auto_throttle() const override;
    
    /**
     * @brief Check if autotuning is supported in this mode
     * 
     * @return true - AUTO mode supports autotuning via switch
     * 
     * @details Allows automatic controller tuning to be activated during
     *          autonomous flight for optimizing control performance.
     */
    bool mode_allows_autotuning() const override { return true; }

    /**
     * @brief Check if aircraft is performing landing operations
     * 
     * @return true if current mission command is a landing sequence
     * 
     * @details Identifies when the aircraft is executing autonomous landing
     *          commands for appropriate control law selection and safety systems.
     */
    bool is_landing() const override;

    /**
     * @brief Initialize navigation delay command
     * 
     * @param cmd Mission command containing delay parameters
     * 
     * @details Sets up a timed delay in mission progression, allowing for
     *          operations like payload deployment, sensor warm-up, or coordination
     *          with other systems before continuing the mission.
     * 
     * @see verify_nav_delay() for delay completion checking
     */
    void do_nav_delay(const AP_Mission::Mission_Command& cmd);
    
    /**
     * @brief Check if navigation delay has completed
     * 
     * @param cmd Mission command being verified
     * 
     * @return true if delay period has elapsed
     * @return false if still waiting for delay completion
     * 
     * @details Monitors delay timer and determines when mission can proceed
     *          to the next command in the sequence.
     * 
     * @see do_nav_delay() for delay initialization
     */
    bool verify_nav_delay(const AP_Mission::Mission_Command& cmd);

    /**
     * @brief Verify altitude wait condition completion
     * 
     * @param cmd Mission command with altitude wait parameters
     * 
     * @return true if altitude condition has been met
     * @return false if still waiting for altitude target
     * 
     * @details Checks if aircraft has reached the specified altitude condition
     *          and optionally performs servo wiggling to indicate waiting status
     *          to ground observers or camera stabilization systems.
     */
    bool verify_altitude_wait(const AP_Mission::Mission_Command& cmd);

    /**
     * @brief Execute AUTO mode control loop
     * 
     * @details Runs mission command processing, navigation control, and
     *          automated systems coordination for autonomous flight operation.
     */
    void run() override;

#if MODE_AUTOLAND_ENABLED   
    /**
     * @brief Check if autoland direction capture is supported
     * 
     * @return true - AUTO mode supports autoland direction capture
     * 
     * @details AUTO mode can capture takeoff direction for consistent automated
     *          landing approaches when AUTOLAND functionality is enabled.
     */
    bool allows_autoland_direction_capture() const override { return true; }
#endif

#if AP_PLANE_GLIDER_PULLUP_ENABLED
    /**
     * @brief Check if aircraft is currently in pullup maneuver
     * 
     * @return true if pullup maneuver is active
     * 
     * @details Glider pullup maneuvers convert airspeed to altitude for energy
     *          management and terrain clearance in autonomous soaring flight.
     * 
     * @note Only available when glider pullup functionality is compiled
     * @see GliderPullup class for pullup maneuver implementation
     */
    bool in_pullup() const { return pullup.in_pullup(); }
#endif

protected:

    /**
     * @brief AUTO mode entry validation and initialization
     * 
     * @return true if AUTO mode can be entered safely
     * @return false if entry should be rejected
     * 
     * @details Validates that a mission is loaded and ready for execution,
     *          performs mission consistency checks, and initializes autonomous
     *          flight systems for safe mission execution.
     */
    bool _enter() override;
    
    /**
     * @brief AUTO mode cleanup when exiting
     * 
     * @details Performs cleanup of mission state, resets navigation systems,
     *          and ensures clean transition when leaving autonomous mode.
     */
    void _exit() override;
    
    /**
     * @brief AUTO mode specific pre-arm checks
     * 
     * @param buflen Size of error message buffer
     * @param buffer Buffer for error message if checks fail
     * 
     * @return true if AUTO mode pre-arm checks pass
     * @return false if mission validation fails
     * 
     * @details Validates mission integrity, waypoint reachability, and
     *          autonomous flight system readiness before allowing arming.
     */
    bool _pre_arm_checks(size_t buflen, char *buffer) const override;

private:

    /**
     * @struct nav_delay
     * @brief Navigation delay timing control
     * 
     * @details Manages timed delays in mission progression for coordination
     *          with external systems or time-sensitive operations.
     */
    struct {
        uint32_t time_max_ms;   ///< Maximum delay duration in milliseconds
        uint32_t time_start_ms; ///< Delay start time for elapsed time calculation
    } nav_delay;

    /**
     * @brief Perform servo wiggling during altitude wait
     * 
     * @details Moves control surfaces in a pattern during NAV_ALTITUDE_WAIT
     *          commands to indicate to ground observers that the aircraft is
     *          actively waiting and systems are operational.
     * 
     * @note Helps distinguish waiting from system failure or loss of control
     */
    void wiggle_servos();
    
    /**
     * @struct wiggle
     * @brief Servo wiggling state for altitude wait operations
     * 
     * @details Tracks servo wiggling sequence and timing during altitude
     *          wait commands to provide visual indication of system status.
     */
    struct {
        uint8_t stage;      ///< Current stage of wiggling sequence (0-3)
        uint32_t last_ms;   ///< Last update time for wiggling timing
    } wiggle;

#if AP_PLANE_GLIDER_PULLUP_ENABLED
    /**
     * @brief Glider pullup maneuver controller
     * 
     * @details Manages energy conversion pullup maneuvers for gliders and
     *          powered aircraft in soaring operations, converting airspeed
     *          to altitude for energy management and terrain avoidance.
     * 
     * @note Only available when glider pullup functionality is compiled
     * @see GliderPullup class for detailed pullup control implementation
     */
    GliderPullup pullup;
#endif // AP_PLANE_GLIDER_PULLUP_ENABLED
};


class ModeAutoTune : public Mode
{
public:

    Number mode_number() const override { return Number::AUTOTUNE; }
    const char *name() const override { return "AUTOTUNE"; }
    const char *name4() const override { return "ATUN"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;
    
    bool mode_allows_autotuning() const override { return true; }

    void run() override;

#if MODE_AUTOLAND_ENABLED   
    // true if mode allows landing direction to be set on first takeoff after arm in this mode 
    bool allows_autoland_direction_capture() const override { return true; }
#endif
    
protected:

    bool _enter() override;
};

/**
 * @class ModeGuided
 * @brief Ground control station guided flight mode
 * 
 * @details GUIDED mode provides real-time autonomous flight control where the aircraft
 *          follows navigation commands sent dynamically from a ground control station
 *          or companion computer. Unlike AUTO mode which follows pre-programmed missions,
 *          GUIDED mode accepts target locations and flight parameters in real-time.
 * 
 *          Key capabilities:
 *          - Real-time waypoint updates from ground control station
 *          - Dynamic airspeed and altitude commands
 *          - Circular loiter patterns with configurable radius and direction
 *          - Integration with offboard guidance systems and companion computers
 *          - Support for both traditional fixed-wing and VTOL operations
 * 
 *          Typical applications:
 *          - Search and rescue operations with dynamic target updates
 *          - Surveillance missions with real-time area adjustments
 *          - Research flights with adaptive flight patterns
 *          - Integration with external planning systems
 * 
 * @note Requires active communication link with ground control station
 * @warning Loss of communication may trigger failsafe return-to-launch behavior
 * 
 * @see handle_guided_request() for processing real-time navigation commands
 * @see ModeAuto for pre-programmed mission execution
 */
class ModeGuided : public Mode
{
public:

    /// @brief Return unique mode identifier
    Number mode_number() const override { return Number::GUIDED; }
    
    /// @brief Return human-readable mode name
    const char *name() const override { return "GUIDED"; }
    
    /// @brief Return 4-character abbreviated name
    const char *name4() const override { return "GUID"; }

    /**
     * @brief Update guided flight control logic
     * 
     * @details Processes current guided target, manages navigation towards the
     *          target location, and handles transitions between different guided
     *          flight patterns (straight-line navigation, loiter, etc.).
     */
    void update() override;

    /**
     * @brief Execute guided navigation commands
     * 
     * @details Implements navigation towards the current guided target using
     *          appropriate flight patterns and altitude/airspeed management
     *          as specified by the most recent guided command.
     */
    void navigate() override;

    /**
     * @brief Identify this as a guided mode
     * 
     * @return true - This is a guided flight mode
     * 
     * @details Indicates that this mode accepts real-time navigation commands
     *          from external sources and provides guided flight capabilities.
     */
    virtual bool is_guided_mode() const override { return true; }

    /**
     * @brief Check if throttle nudging is allowed
     * 
     * @return true - GUIDED mode allows pilot throttle override
     * 
     * @details Pilot can provide throttle input to modify automated throttle
     *          control while maintaining guided navigation for operational flexibility.
     */
    bool allows_throttle_nudging() const override { return true; }

    /**
     * @brief Check if mode performs automatic navigation
     * 
     * @return true - GUIDED mode provides automatic navigation
     * 
     * @details Mode automatically navigates to guided targets without requiring
     *          pilot stick inputs for navigation control.
     */
    bool does_auto_navigation() const override { return true; }

    /**
     * @brief Check if mode performs automatic throttle control
     * 
     * @return true - GUIDED mode provides automatic throttle management
     * 
     * @details Mode uses TECS or similar systems for automated airspeed and
     *          altitude control to maintain efficient guided flight operations.
     */
    bool does_auto_throttle() const override { return true; }

    /**
     * @brief Process guided target request from ground control station
     * 
     * @param target_loc Target location to navigate to
     * 
     * @return true if guided request was accepted and processed
     * @return false if request was invalid or could not be processed
     * 
     * @details Validates and processes real-time navigation commands from
     *          ground control stations, updating the current flight target
     *          and navigation parameters for immediate execution.
     * 
     * @note This is the primary interface for real-time guided control
     */
    bool handle_guided_request(Location target_loc) override;

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    /**
     * @brief Handle guided airspeed change command
     * 
     * @param airspeed Target airspeed in m/s
     * @param acceleration Maximum acceleration for airspeed change in m/s²
     * 
     * @return true if airspeed command was accepted
     * @return false if command was invalid or rejected
     * 
     * @details Processes airspeed change commands typically sent from companion
     *          computers or advanced ground control systems that require precise
     *          airspeed control with specified acceleration limits.
     * 
     * @note Only available when offboard guided slew functionality is enabled
     * @see GUIDED_OPTIONS parameter for offboard guidance configuration
     */
    bool handle_change_airspeed(const float airspeed, const float acceleration);
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED

    /**
     * @brief Set loiter radius and direction for guided flight
     * 
     * @param radius Loiter radius in meters (positive value)
     * @param direction_is_ccw True for counter-clockwise, false for clockwise
     * 
     * @details Configures circular loiter patterns for guided mode operations,
     *          allowing dynamic adjustment of loiter parameters during flight
     *          for optimal positioning and operational requirements.
     * 
     * @note Radius is stored as signed value with direction encoded in sign
     */
    void set_radius_and_direction(const float radius, const bool direction_is_ccw);

    /**
     * @brief Update target altitude for guided operations
     * 
     * @details Manages altitude targets for guided flight, integrating with
     *          terrain following, altitude constraints, and energy management
     *          systems to maintain safe and efficient guided operations.
     */
    void update_target_altitude() override;

protected:

    /**
     * @brief GUIDED mode entry validation
     * 
     * @return true if GUIDED mode can be entered
     * 
     * @details Validates that guided flight systems are ready and initializes
     *          guided navigation state for safe mode entry.
     */
    bool _enter() override;
    
    /**
     * @brief GUIDED mode pre-arm checks
     * 
     * @param buflen Size of error message buffer (unused)
     * @param buffer Buffer for error message (unused)
     * 
     * @return true - GUIDED mode has no specific pre-arm requirements
     * 
     * @details GUIDED mode does not require additional pre-arm validation
     *          beyond standard vehicle pre-arm checks.
     */
    bool _pre_arm_checks(size_t buflen, char *buffer) const override { return true; }
    
#if AP_QUICKTUNE_ENABLED
    /**
     * @brief Check if quicktune is supported
     * 
     * @return true - GUIDED mode supports quicktune for parameter optimization
     * 
     * @details Allows rapid controller parameter tuning during guided flight
     *          operations for optimal performance characterization.
     */
    bool supports_quicktune() const override { return true; }
#endif

private:
    /**
     * @brief Active loiter radius in meters
     * 
     * @details Stores the current loiter radius for guided circular flight patterns.
     *          Positive values indicate counter-clockwise loiter, negative values
     *          indicate clockwise loiter direction.
     */
    float active_radius_m;
};

class ModeCircle: public Mode
{
public:

    Number mode_number() const override { return Number::CIRCLE; }
    const char *name() const override { return "CIRCLE"; }
    const char *name4() const override { return "CIRC"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    bool does_auto_navigation() const override { return true; }

    bool does_auto_throttle() const override { return true; }

protected:

    bool _enter() override;
};

class ModeLoiter : public Mode
{
public:

    Number mode_number() const override { return Number::LOITER; }
    const char *name() const override { return "LOITER"; }
    const char *name4() const override { return "LOIT"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void navigate() override;

    bool isHeadingLinedUp(const Location loiterCenterLoc, const Location targetLoc);
    bool isHeadingLinedUp_cd(const int32_t bearing_cd, const int32_t heading_cd);
    bool isHeadingLinedUp_cd(const int32_t bearing_cd);

    bool allows_throttle_nudging() const override { return true; }

    bool does_auto_navigation() const override { return true; }

    bool does_auto_throttle() const override { return true; }

    bool allows_terrain_disable() const override { return true; }

    void update_target_altitude() override;
    
    bool mode_allows_autotuning() const override { return true; }

protected:

    bool _enter() override;
};

#if HAL_QUADPLANE_ENABLED
class ModeLoiterAltQLand : public ModeLoiter
{
public:

    Number mode_number() const override { return Number::LOITER_ALT_QLAND; }
    const char *name() const override { return "Loiter to QLAND"; }
    const char *name4() const override { return "L2QL"; }

    // handle a guided target request from GCS
    bool handle_guided_request(Location target_loc) override;

protected:
    bool _enter() override;

    void navigate() override;

private:
    void switch_qland();

};
#endif // HAL_QUADPLANE_ENABLED

/**
 * @class ModeManual
 * @brief Direct manual control flight mode
 * 
 * @details MANUAL mode provides completely direct pilot control with no computer
 *          assistance for stabilization or navigation. All control surfaces respond
 *          directly to pilot stick inputs without any electronic intervention.
 * 
 *          Flight characteristics:
 *          - Direct pilot control of all flight surfaces
 *          - No attitude stabilization or assistance
 *          - No automatic throttle management
 *          - Minimal electronic intervention
 *          - Requires skilled pilot for safe operation
 * 
 *          This mode is primarily used for:
 *          - Emergency situations when electronic systems fail
 *          - Highly skilled pilot operations
 *          - Testing and validation of control surface responses
 *          - Flight training in basic aircraft handling
 * 
 * @warning Requires experienced pilot skills - no electronic safety assistance
 * @warning Aircraft can easily stall, spin, or enter dangerous attitudes
 * 
 * @note Considered the most basic flight mode with minimal computer involvement
 * @see ModeStabilize for pilot control with attitude stabilization
 */
class ModeManual : public Mode
{
public:

    /// @brief Return unique mode identifier
    Number mode_number() const override { return Number::MANUAL; }
    
    /// @brief Return human-readable mode name
    const char *name() const override { return "MANUAL"; }
    
    /// @brief Return 4-character abbreviated name
    const char *name4() const override { return "MANU"; }

    /**
     * @brief Update manual control logic
     * 
     * @details Processes pilot inputs and passes them directly to control surfaces
     *          with minimal processing or filtering. Maintains direct control
     *          responsiveness without electronic intervention.
     */
    void update() override;

    /**
     * @brief Execute manual mode control loop
     * 
     * @details Outputs direct pilot control commands to servos and motors
     *          without stabilization or automated assistance systems.
     */
    void run() override;

    /**
     * @brief Check if throttle limits should be applied
     * 
     * @return true if standard throttle limits should be enforced
     * 
     * @details Determines whether normal throttle minimum and maximum limits
     *          are applied in manual mode for basic safety protection.
     */
    bool use_throttle_limits() const override;

    /**
     * @brief Check if battery voltage compensation should be applied
     * 
     * @return false - Manual mode uses direct throttle control
     * 
     * @details Manual mode provides direct pilot throttle control without
     *          voltage compensation to maintain immediate response characteristics.
     */
    bool use_battery_compensation() const override { return false; }

#if MODE_AUTOLAND_ENABLED   
    // true if mode allows landing direction to be set on first takeoff after arm in this mode 
    bool allows_autoland_direction_capture() const override { return true; }
#endif

};


/**
 * @class ModeRTL
 * @brief Return-to-Launch autonomous flight mode
 * 
 * @details RTL mode provides automatic return to the launch location (home position)
 *          with autonomous landing capability. This is a critical safety mode that
 *          is often triggered automatically by failsafe systems when communication
 *          is lost or battery levels become critical.
 * 
 *          RTL flight sequence:
 *          1. Climb to RTL altitude if below safe return height
 *          2. Navigate directly toward home location using optimal flight path
 *          3. Perform coordinated approach to home location
 *          4. Execute autonomous landing sequence (if configured)
 *          5. For quadplane aircraft, may switch to QRTL for vertical landing
 * 
 *          Safety features:
 *          - Automatic altitude management for terrain and obstacle clearance
 *          - Integration with geofencing systems for safe return paths
 *          - Battery monitoring with alternative landing site selection
 *          - Failsafe activation compatibility for emergency situations
 * 
 * @note Home location must be set (GPS lock acquired) before RTL can operate
 * @warning RTL may not be appropriate for all emergency situations - pilot judgment required
 * 
 * @see ModeAuto for complex mission-based autonomous flight
 * @see switch_QRTL() for quadplane vertical return and landing
 */
class ModeRTL : public Mode
{
public:

    /// @brief Return unique mode identifier
    Number mode_number() const override { return Number::RTL; }
    
    /// @brief Return human-readable mode name
    const char *name() const override { return "RTL"; }
    
    /// @brief Return 4-character abbreviated name
    const char *name4() const override { return "RTL "; }

    /**
     * @brief Update RTL control logic
     * 
     * @details Manages return-to-launch flight sequence including altitude
     *          management, navigation towards home, approach planning, and
     *          coordination with landing systems for safe autonomous return.
     */
    void update() override;

    /**
     * @brief Execute RTL navigation commands
     * 
     * @details Implements navigation towards home location with appropriate
     *          altitude management, obstacle avoidance, and approach patterns
     *          for safe and efficient return-to-launch operations.
     */
    void navigate() override;

    /**
     * @brief Check if throttle nudging is allowed
     * 
     * @return true - RTL mode allows pilot throttle override
     * 
     * @details Pilot can provide throttle input during RTL operations for
     *          energy management or to handle unexpected conditions while
     *          maintaining autonomous navigation to home.
     */
    bool allows_throttle_nudging() const override { return true; }

    /**
     * @brief Check if mode performs automatic navigation
     * 
     * @return true - RTL mode provides fully automatic navigation
     * 
     * @details RTL automatically navigates to the home location without
     *          requiring pilot navigation inputs, providing autonomous
     *          return capability for safety and convenience.
     */
    bool does_auto_navigation() const override { return true; }

    /**
     * @brief Check if mode performs automatic throttle control
     * 
     * @return true - RTL mode provides automatic throttle management
     * 
     * @details RTL uses TECS and energy management systems for efficient
     *          return flight with optimal airspeed and altitude control.
     */
    bool does_auto_throttle() const override { return true; }

protected:

    /**
     * @brief RTL mode entry validation
     * 
     * @return true if RTL mode can be entered safely
     * 
     * @details Validates that home location is set, GPS has adequate fix,
     *          and RTL parameters are configured for safe return-to-launch
     *          operations before allowing mode entry.
     */
    bool _enter() override;
    
    /**
     * @brief RTL mode pre-arm checks
     * 
     * @param buflen Size of error message buffer (unused)
     * @param buffer Buffer for error message (unused)
     * 
     * @return false - RTL mode should not be used for arming
     * 
     * @details RTL is a return/recovery mode and should not be used as an
     *          initial arming mode. Prevents accidental arming in RTL mode.
     */
    bool _pre_arm_checks(size_t buflen, char *buffer) const override { return false; }

private:

    /**
     * @brief Evaluate switch to QRTL for quadplane aircraft
     * 
     * @return true if switch to QRTL was initiated
     * @return false if QRTL switch not appropriate or not available
     * 
     * @details For quadplane aircraft, evaluates whether to switch from
     *          fixed-wing RTL to VTOL QRTL mode based on distance to home,
     *          altitude, and operational parameters for optimal landing approach.
     * 
     * @note Only functional on quadplane-enabled aircraft builds
     * @see ModeQRTL for VTOL return-to-launch implementation
     */
    bool switch_QRTL();
};

class ModeStabilize : public Mode
{
public:

    Number mode_number() const override { return Number::STABILIZE; }
    const char *name() const override { return "STABILIZE"; }
    const char *name4() const override { return "STAB"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void run() override;

#if MODE_AUTOLAND_ENABLED   
    // true if mode allows landing direction to be set on first takeoff after arm in this mode 
    bool allows_autoland_direction_capture() const override { return true; }
#endif

private:
    void stabilize_stick_mixing_direct();

};

class ModeTraining : public Mode
{
public:

    Number mode_number() const override { return Number::TRAINING; }
    const char *name() const override { return "TRAINING"; }
    const char *name4() const override { return "TRAN"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void run() override;

#if MODE_AUTOLAND_ENABLED   
    // true if mode allows landing direction to be set on first takeoff after arm in this mode 
    bool allows_autoland_direction_capture() const override { return true; }
#endif
};

class ModeInitializing : public Mode
{
public:

    Number mode_number() const override { return Number::INITIALISING; }
    const char *name() const override { return "INITIALISING"; }
    const char *name4() const override { return "INIT"; }

    bool _enter() override { return false; }

    // methods that affect movement of the vehicle in this mode
    void update() override { }

    bool allows_throttle_nudging() const override { return true; }

    bool does_auto_throttle() const override { return true; }

protected:
    bool _pre_arm_checks(size_t buflen, char *buffer) const override { return false; }

};

class ModeFBWA : public Mode
{
public:

    Number mode_number() const override { return Number::FLY_BY_WIRE_A; }
    const char *name() const override { return "FLY_BY_WIRE_A"; }
    const char *name4() const override { return "FBWA"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;
    
    bool mode_allows_autotuning() const override { return true; }

    void run() override;

#if MODE_AUTOLAND_ENABLED   
    // true if mode allows landing direction to be set on first takeoff after arm in this mode 
    bool allows_autoland_direction_capture() const override { return true; }
#endif

};

class ModeFBWB : public Mode
{
public:

    Number mode_number() const override { return Number::FLY_BY_WIRE_B; }
    const char *name() const override { return "FLY_BY_WIRE_B"; }
    const char *name4() const override { return "FBWB"; }

    bool allows_terrain_disable() const override { return true; }

    bool does_automatic_thermal_switch() const override { return true; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    bool does_auto_throttle() const override { return true; }
    
    bool mode_allows_autotuning() const override { return true; }

    void update_target_altitude() override {};

protected:

    bool _enter() override;
};

class ModeCruise : public Mode
{
public:

    Number mode_number() const override { return Number::CRUISE; }
    const char *name() const override { return "CRUISE"; }
    const char *name4() const override { return "CRUS"; }

    bool allows_terrain_disable() const override { return true; }

    bool does_automatic_thermal_switch() const override { return true; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void navigate() override;

    bool get_target_heading_cd(int32_t &target_heading) const;

    bool does_auto_throttle() const override { return true; }

    void update_target_altitude() override {};

protected:

    bool _enter() override;

    bool locked_heading;
    int32_t locked_heading_cd;
    uint32_t lock_timer_ms;
};

#if HAL_ADSB_ENABLED
class ModeAvoidADSB : public Mode
{
public:

    Number mode_number() const override { return Number::AVOID_ADSB; }
    const char *name() const override { return "AVOID_ADSB"; }
    const char *name4() const override { return "AVOI"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void navigate() override;

    virtual bool is_guided_mode() const override { return true; }

    bool does_auto_throttle() const override { return true; }

protected:

    bool _enter() override;
};
#endif

#if HAL_QUADPLANE_ENABLED
class ModeQStabilize : public Mode
{
public:

    Number mode_number() const override { return Number::QSTABILIZE; }
    const char *name() const override { return "QSTABILIZE"; }
    const char *name4() const override { return "QSTB"; }

    bool is_vtol_mode() const override { return true; }
    bool is_vtol_man_throttle() const override { return true; }
    virtual bool is_vtol_man_mode() const override { return true; }
    bool allows_throttle_nudging() const override { return true; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    // used as a base class for all Q modes
    bool _enter() override;

    void run() override;

#if AP_PLANE_SYSTEMID_ENABLED
    // does this mode support systemid?
    bool supports_systemid() const override { return true; }
#endif
    
protected:
private:

    void set_tailsitter_roll_pitch(const float roll_input, const float pitch_input);
    void set_limited_roll_pitch(const float roll_input, const float pitch_input);

};

class ModeQHover : public Mode
{
public:

    Number mode_number() const override { return Number::QHOVER; }
    const char *name() const override { return "QHOVER"; }
    const char *name4() const override { return "QHOV"; }

    bool is_vtol_mode() const override { return true; }
    virtual bool is_vtol_man_mode() const override { return true; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void run() override;

#if AP_PLANE_SYSTEMID_ENABLED
    // does this mode support systemid?
    bool supports_systemid() const override { return true; }
#endif
    
protected:

    bool _enter() override;
#if AP_QUICKTUNE_ENABLED
    bool supports_quicktune() const override { return true; }
#endif
};

class ModeQLoiter : public Mode
{
friend class QuadPlane;
friend class ModeQLand;
friend class Plane;

public:

    Number mode_number() const override { return Number::QLOITER; }
    const char *name() const override { return "QLOITER"; }
    const char *name4() const override { return "QLOT"; }

    bool is_vtol_mode() const override { return true; }
    virtual bool is_vtol_man_mode() const override { return true; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void run() override;

#if AP_PLANE_SYSTEMID_ENABLED
    // does this mode support systemid?
    bool supports_systemid() const override { return true; }
#endif
    
protected:

    bool _enter() override;
    uint32_t last_target_loc_set_ms;

#if AP_QUICKTUNE_ENABLED
    bool supports_quicktune() const override { return true; }
#endif
};

class ModeQLand : public Mode
{
public:
    Number mode_number() const override { return Number::QLAND; }
    const char *name() const override { return "QLAND"; }
    const char *name4() const override { return "QLND"; }

    bool is_vtol_mode() const override { return true; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void run() override;

protected:

    bool _enter() override;
    bool _pre_arm_checks(size_t buflen, char *buffer) const override { return false; }
};

class ModeQRTL : public Mode
{
public:

    Number mode_number() const override { return Number::QRTL; }
    const char *name() const override { return "QRTL"; }
    const char *name4() const override { return "QRTL"; }

    bool is_vtol_mode() const override { return true; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void run() override;

    bool does_auto_throttle() const override { return true; }

    void update_target_altitude() override;

    bool allows_throttle_nudging() const override;

    float get_VTOL_return_radius() const;

protected:

    bool _enter() override;
    bool _pre_arm_checks(size_t buflen, char *buffer) const override { return false; }

private:

    enum class SubMode {
        climb,
        RTL,
    } submode;
};

class ModeQAcro : public Mode
{
public:

    Number mode_number() const override { return Number::QACRO; }
    const char *name() const override { return "QACRO"; }
    const char *name4() const override { return "QACO"; }

    bool is_vtol_mode() const override { return true; }
    bool is_vtol_man_throttle() const override { return true; }
    virtual bool is_vtol_man_mode() const override { return true; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void run() override;

protected:

    bool _enter() override;
};

#if QAUTOTUNE_ENABLED
class ModeQAutotune : public Mode
{
public:

    Number mode_number() const override { return Number::QAUTOTUNE; }
    const char *name() const override { return "QAUTOTUNE"; }
    const char *name4() const override { return "QATN"; }

    bool is_vtol_mode() const override { return true; }
    virtual bool is_vtol_man_mode() const override { return true; }

    void run() override;

    // methods that affect movement of the vehicle in this mode
    void update() override;

protected:

    bool _enter() override;
    void _exit() override;
};
#endif  // QAUTOTUNE_ENABLED

#endif  // HAL_QUADPLANE_ENABLED

class ModeTakeoff: public Mode
{
public:
    ModeTakeoff();

    Number mode_number() const override { return Number::TAKEOFF; }
    const char *name() const override { return "TAKEOFF"; }
    const char *name4() const override { return "TKOF"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void navigate() override;

    bool allows_throttle_nudging() const override { return true; }

    bool does_auto_navigation() const override { return true; }

    bool does_auto_throttle() const override { return true; }

#if MODE_AUTOLAND_ENABLED   
    /**
     * @brief Check if autoland direction capture is supported
     * 
     * @return true - MANUAL mode supports autoland direction capture
     * 
     * @details Even in manual mode, the autoland system can capture takeoff
     *          direction for potential automated landing operations if needed.
     */
    bool allows_autoland_direction_capture() const override { return true; }
#endif

    // var_info for holding parameter information
    static const struct AP_Param::GroupInfo var_info[];

    AP_Int16 target_alt;
    AP_Int16 level_alt;
    AP_Float ground_pitch;

protected:
    AP_Int16 target_dist;
    AP_Int8 level_pitch;

    bool takeoff_mode_setup;
    Location start_loc;

    bool _enter() override;

private:

    // flag that we have already called autoenable fences once in MODE TAKEOFF
    bool have_autoenabled_fences;

};
#if MODE_AUTOLAND_ENABLED
class ModeAutoLand: public Mode
{
public:
    ModeAutoLand();

    Number mode_number() const override { return Number::AUTOLAND; }
    const char *name() const override { return "AUTOLAND"; }
    const char *name4() const override { return "ALND"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    void navigate() override;

    bool allows_throttle_nudging() const override { return true; }

    bool does_auto_navigation() const override { return true; }

    bool does_auto_throttle() const override { return true; }
    
    bool is_landing() const override;
    
    void check_takeoff_direction(void);

    // return true when lined up correctly from the LOITER_TO_ALT
    bool landing_lined_up(void);

    // see if we should capture the direction
    void arm_check(void);

    // var_info for holding parameter information
    static const struct AP_Param::GroupInfo var_info[];

    AP_Int16 final_wp_alt;
    AP_Int16 final_wp_dist;
    AP_Int16 landing_dir_off;
    AP_Int8  options;
    AP_Int16 terrain_alt_min;

    // Bitfields of AUTOLAND_OPTIONS
    enum class AutoLandOption {
        AUTOLAND_DIR_ON_ARM     = (1U << 0), // set dir for autoland on arm if compass in use.
    };

    enum class AutoLandStage {
        CLIMB,
        LOITER,
        LANDING
    };

    bool autoland_option_is_set(AutoLandOption option) const {
        return (options & int8_t(option)) != 0;
    }

protected:
    bool _enter() override;
    AP_Mission::Mission_Command cmd_climb;
    AP_Mission::Mission_Command cmd_loiter;
    AP_Mission::Mission_Command cmd_land;
    Location land_start;
    AutoLandStage stage;
    void set_autoland_direction(const float heading);
};
#endif
#if HAL_SOARING_ENABLED

class ModeThermal: public Mode
{
public:

    Number mode_number() const override { return Number::THERMAL; }
    const char *name() const override { return "THERMAL"; }
    const char *name4() const override { return "THML"; }

    // methods that affect movement of the vehicle in this mode
    void update() override;

    // Update thermal tracking and exiting logic.
    void update_soaring();

    void navigate() override;

    bool allows_throttle_nudging() const override { return true; }

    bool does_auto_navigation() const override { return true; }

    // true if we are in an auto-throttle mode, which means
    // we need to run the speed/height controller
    bool does_auto_throttle() const override { return true; }

protected:

    bool exit_heading_aligned() const;
    void restore_mode(const char *reason, ModeReason modereason);

    bool _enter() override;
};

#endif
