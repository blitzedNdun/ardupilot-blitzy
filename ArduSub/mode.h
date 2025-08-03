/**
 * @file mode.h
 * @brief ArduSub flight mode definitions and implementations
 * 
 * @details This file contains the complete flight mode system for ArduSub,
 *          implementing the underwater vehicle control modes. The system provides
 *          a hierarchical class structure with a base Mode class and specialized
 *          implementations for different underwater flight behaviors including
 *          manual control, stabilized flight, autonomous navigation, and 
 *          specialized underwater operations like surface tracking.
 * 
 * @note This system operates at the main loop rate (typically 50-400Hz) and
 *       integrates with the ArduPilot navigation, attitude control, and safety systems
 * 
 * @warning Mode transitions must be carefully managed to ensure underwater vehicle
 *          safety, particularly for depth control and emergency surfacing procedures
 * 
 * @author ArduPilot Development Team
 * @date 2023
 * 
 * Source: /ArduSub/mode.h
 */

#pragma once

#include "Sub.h"
class Parameters;
class ParametersG2;

class GCS_Sub;

/**
 * @brief Guided mode sub-states for precise underwater vehicle control
 * 
 * @details Defines the different control methods available in guided mode,
 *          allowing external systems (GCS or companion computers) to control
 *          the submarine using different command types optimized for underwater operations.
 * 
 * The guided mode system provides flexibility for:
 * - Waypoint navigation with depth control
 * - Direct velocity commands for smooth underwater movement
 * - Combined position and velocity control for precision operations
 * - Direct attitude control for advanced maneuvering
 * 
 * @note These modes are internally managed and transition automatically based
 *       on the type of MAVLink commands received from external controllers
 * 
 * Source: /ArduSub/mode.h:10-15
 */
enum GuidedSubMode {
    Guided_WP,          ///< Waypoint-based navigation mode with position targets
    Guided_Velocity,    ///< Direct velocity control mode for smooth movement
    Guided_PosVel,      ///< Combined position and velocity control for precision
    Guided_Angle,       ///< Direct attitude angle control for advanced maneuvering
};

/**
 * @brief Autonomous mode sub-states for mission execution underwater
 * 
 * @details Defines the different autonomous behaviors available during AUTO mode
 *          mission execution. These sub-modes handle various mission command types
 *          and provide specialized autonomous behaviors for underwater vehicles.
 * 
 * The autonomous mode system enables:
 * - Sequential waypoint navigation through underwater missions
 * - Circular patterns for survey and inspection operations
 * - Loitering at specific locations for data collection
 * - Terrain-following operations for seafloor mapping
 * - Integration with external navigation systems
 * 
 * @note Sub-mode transitions occur automatically based on mission commands
 *       loaded from the flight controller's mission storage
 * 
 * @warning Auto_TerrainRecover is critical for avoiding seafloor collisions
 *          and should be used with appropriate terrain databases
 * 
 * Source: /ArduSub/mode.h:54-61
 */
enum AutoSubMode {
    Auto_WP,                ///< Waypoint navigation mode for sequential mission execution
    Auto_CircleMoveToEdge,  ///< Initial movement to circle edge before starting circular pattern
    Auto_Circle,            ///< Circular flight pattern for inspection or survey operations
    Auto_NavGuided,         ///< External navigation guidance integration mode
    Auto_Loiter,            ///< Position hold mode for data collection or waiting
    Auto_TerrainRecover     ///< Terrain avoidance and recovery mode for seafloor operations
};

/**
 * @brief Return-to-Launch state machine for safe underwater vehicle recovery
 * 
 * @details Defines the sequential states for RTL (Return-to-Launch) operations,
 *          providing a structured approach to safely returning the submarine to
 *          the launch position. Each state represents a phase of the return journey
 *          with specific depth and navigation behaviors.
 * 
 * The RTL state machine ensures:
 * - Safe ascent from current depth to navigation depth
 * - Horizontal navigation to home position at safe depth
 * - Controlled descent and final positioning
 * - Emergency surfacing capability if needed
 * 
 * State transitions are automatic and based on:
 * - Distance to home position
 * - Depth achievement criteria  
 * - Navigation accuracy requirements
 * - Safety timeout mechanisms
 * 
 * @note RTL behavior is highly configurable through parameters to accommodate
 *       different operational requirements and underwater environments
 * 
 * @warning RTL_Land state for submarines typically means controlled positioning
 *          rather than actual seafloor landing, unless specifically configured
 * 
 * Source: /ArduSub/mode.h:69-75
 */
enum RTLState {
    RTL_InitialClimb,   ///< Initial ascent to safe navigation depth from current position
    RTL_ReturnHome,     ///< Horizontal navigation to home position at navigation depth
    RTL_LoiterAtHome,   ///< Position hold at home location for stability and verification
    RTL_FinalDescent,   ///< Controlled descent to final approach depth or surface
    RTL_Land            ///< Final positioning or controlled surface arrival
};

/**
 * @brief Base class for all ArduSub flight modes
 * 
 * @details The Mode class provides the fundamental interface and common functionality
 *          for all submarine flight modes. It implements a polymorphic design pattern
 *          where each derived mode class provides specific implementations for underwater
 *          vehicle control behaviors while sharing common infrastructure.
 * 
 * Key architectural features:
 * - Pure virtual interface requiring mode-specific implementations
 * - Common utility functions for pilot input processing and navigation
 * - Shared access to vehicle subsystems through protected member references
 * - Mode state management and transition safety validation
 * - Integration with ArduPilot's scheduler and main control loops
 * 
 * The class operates within the main vehicle control loop at rates up to 400Hz,
 * providing real-time control for underwater vehicle operations including:
 * - Attitude stabilization and control
 * - Depth and position management
 * - Navigation and mission execution
 * - Safety monitoring and emergency procedures
 * 
 * @note This class cannot be instantiated directly - use derived mode classes
 * @warning Mode implementations must be real-time safe and complete execution
 *          within the allocated time slice to maintain vehicle stability
 * 
 * Source: /ArduSub/mode.h:84-411
 */
class Mode
{

public:

    /**
     * @brief Flight mode enumeration for ArduSub underwater vehicles
     * 
     * @details Defines all available flight modes for submarine operations,
     *          each optimized for different underwater control requirements
     *          and pilot skill levels. Mode numbers are standardized across
     *          the ArduPilot ecosystem for consistency with ground control stations.
     * 
     * Mode categories:
     * - Manual modes (0-2): Direct pilot control with varying stabilization
     * - Autonomous modes (3-4): Full autopilot control for missions
     * - Assisted modes (7,16,21): Pilot-assisted operations with automation
     * - Utility modes (9,19,20): Special-purpose operations
     * 
     * @note Mode availability may be restricted based on sensor health,
     *       GPS status, and pre-arm safety checks
     * 
     * @warning Some modes require specific hardware (GPS, depth sensors)
     *          and may be unavailable if prerequisites are not met
     * 
     * Source: /ArduSub/mode.h:90-103
     */
    enum class Number : uint8_t {
        STABILIZE =     0,  ///< Manual angle control with manual depth/throttle, stabilized attitude
        ACRO =          1,  ///< Manual body-frame angular rate control with manual depth/throttle
        ALT_HOLD =      2,  ///< Manual attitude control with automatic depth/throttle control
        AUTO =          3,  ///< Fully autonomous waypoint navigation using pre-loaded mission commands
        GUIDED =        4,  ///< External computer control via MAVLink position/velocity commands
        CIRCLE =        7,  ///< Autonomous circular flight pattern with automatic depth control
        SURFACE =       9,  ///< Emergency surface mode, automatic ascent with manual horizontal control
        POSHOLD =      16,  ///< 3D position hold with manual override capability and automatic depth
        MANUAL =       19,  ///< Direct motor control pass-through with no stabilization assistance
        MOTOR_DETECT = 20,  ///< Automated motor orientation detection for initial vehicle setup
        SURFTRAK =     21   ///< Seafloor tracking mode maintaining constant distance above bottom
        // Mode number 30 reserved for "offboard" for external/lua control.
    };

    /**
     * @brief Default constructor for Mode base class
     * 
     * @details Initializes the mode base class with references to vehicle subsystems
     *          and sets up the common infrastructure required by all flight modes.
     *          Constructor establishes connections to:
     * 
     * - Parameter system for configuration access
     * - Navigation and attitude control systems
     * - Motor control and actuation systems
     * - Communication and telemetry systems
     * - Safety monitoring and arming systems
     * 
     * @note Constructor does not perform mode-specific initialization - 
     *       use init() method for mode-specific setup
     * 
     * @warning Constructor must complete quickly to avoid delaying system initialization
     * 
     * Source: /ArduSub/mode.h:106
     */
    Mode(void);

    /**
     * @brief Prevent copying of Mode objects
     * 
     * @details Mode objects represent singleton flight control states and should
     *          never be copied. This macro prevents accidental copying which could
     *          lead to inconsistent vehicle state or control conflicts.
     * 
     * @note Use mode transitions via set_mode() instead of object copying
     * 
     * Source: /ArduSub/mode.h:109
     */
    CLASS_NO_COPY(Mode);

    /**
     * @brief Initialize mode-specific systems and validate entry conditions
     * 
     * @details Called when transitioning into this flight mode. Performs mode-specific
     *          initialization including control system setup, target initialization,
     *          and safety validation. This method must prepare the mode for immediate
     *          operation by the run() method.
     * 
     * Typical initialization tasks:
     * - Reset control targets and integrators
     * - Validate sensor requirements (GPS, depth sensors)
     * - Initialize navigation waypoints or position targets
     * - Configure attitude and position control parameters
     * - Perform safety checks and pre-conditions
     * 
     * @param[in] ignore_checks Skip safety validation if true (emergency use only)
     * 
     * @return true if initialization successful and mode ready for operation
     * @return false if initialization failed and mode change should be rejected
     * 
     * @note Default implementation allows all modes - derived classes should override
     *       to implement specific initialization requirements
     * 
     * @warning If init() returns false, the vehicle will remain in the previous mode
     *          or fall back to a safe mode like MANUAL or STABILIZE
     * 
     * Source: /ArduSub/mode.h:112
     */
    virtual bool init(bool ignore_checks) { return true; }
    
    /**
     * @brief Main mode execution method called at main loop rate
     * 
     * @details Pure virtual method that must be implemented by all derived mode classes.
     *          Called continuously at the main loop rate (typically 50-400Hz) to execute
     *          the mode's control logic. This is where the primary flight control
     *          algorithms are executed.
     * 
     * Typical run() method responsibilities:
     * - Read and process pilot inputs (RC channels)
     * - Execute navigation and guidance algorithms
     * - Generate attitude and position control targets
     * - Update motor outputs through control systems
     * - Monitor safety conditions and trigger failsafes
     * - Update telemetry and logging data
     * 
     * @note This method must complete execution within the allocated time slice
     *       to maintain real-time performance and vehicle stability
     * 
     * @warning run() method must never block or perform long-running operations
     *          as this would disrupt the real-time control system
     * 
     * Source: /ArduSub/mode.h:113
     */
    virtual void run() = 0;
    
    /**
     * @brief Check if mode requires GPS for operation
     * 
     * @details Pure virtual method indicating whether this flight mode requires
     *          a valid GPS fix for safe operation. Used by the arming system
     *          and mode transition logic to prevent unsafe mode changes.
     * 
     * @return true if mode requires GPS lock and position accuracy
     * @return false if mode can operate without GPS (using other sensors)
     * 
     * @note GPS requirement affects pre-arm checks and automatic failsafe responses
     * 
     * @warning Modes requiring GPS will be unavailable without valid position fix
     * 
     * Source: /ArduSub/mode.h:114
     */
    virtual bool requires_GPS() const = 0;
    
    /**
     * @brief Check if mode requires altitude/depth sensing for operation
     * 
     * @details Pure virtual method indicating whether this flight mode requires
     *          valid depth or altitude measurements for safe operation. Critical
     *          for underwater vehicles where depth control is essential for safety.
     * 
     * @return true if mode requires barometer, depth sensor, or GPS altitude
     * @return false if mode can operate without altitude/depth sensing
     * 
     * @note Altitude requirement affects sensor validation and arming conditions
     * 
     * @warning Underwater modes typically require depth sensing to prevent
     *          uncontrolled ascent or descent
     * 
     * Source: /ArduSub/mode.h:115
     */
    virtual bool requires_altitude() const = 0;
    
    /**
     * @brief Check if mode allows vehicle arming
     * 
     * @details Pure virtual method determining whether the vehicle can be armed
     *          (motors enabled) while in this flight mode. Some modes may be
     *          used for ground testing or configuration and should not allow arming.
     * 
     * @param[in] from_gcs True if arming request originated from ground control station
     * 
     * @return true if vehicle arming is permitted in this mode
     * @return false if arming should be prevented for safety
     * 
     * @note from_gcs parameter allows different arming policies for GCS vs RC transmitter
     * 
     * @warning Modes that don't allow arming cannot be used for actual flight operations
     * 
     * Source: /ArduSub/mode.h:116
     */
    virtual bool allows_arming(bool from_gcs) const = 0;
    
    /**
     * @brief Check if mode operates as an autopilot
     * 
     * @details Virtual method indicating whether this mode provides autonomous
     *          flight control without requiring continuous pilot input. Used
     *          for telemetry reporting and ground control station display.
     * 
     * @return true if mode provides autonomous control (autopilot mode)
     * @return false if mode requires active pilot control (manual mode)
     * 
     * @note Default implementation returns false - autonomous modes override to return true
     * 
     * Source: /ArduSub/mode.h:117
     */
    virtual bool is_autopilot() const { return false; }
    
    /**
     * @brief Check if mode accepts external guidance commands
     * 
     * @details Virtual method indicating whether this mode can accept real-time
     *          navigation commands from external systems via MAVLink guided mode
     *          messages. Used to enable external computer control integration.
     * 
     * @return true if mode accepts guided commands (position, velocity, attitude)
     * @return false if mode does not support external guidance
     * 
     * @note Default implementation returns false - only guided modes override to return true
     * 
     * Source: /ArduSub/mode.h:118
     */
    virtual bool in_guided_mode() const { return false; }

    /**
     * @brief Get human-readable mode name
     * 
     * @details Pure virtual method returning the full descriptive name of this
     *          flight mode for display in ground control stations, telemetry,
     *          and logging systems.
     * 
     * @return Null-terminated string containing the mode name (e.g., "STABILIZE")
     * 
     * @note Name should be uppercase and descriptive for user interfaces
     * 
     * Source: /ArduSub/mode.h:121
     */
    virtual const char *name() const = 0;
    
    /**
     * @brief Get 4-character abbreviated mode name
     * 
     * @details Pure virtual method returning a 4-character abbreviated version
     *          of the mode name for use in space-constrained displays like
     *          on-screen displays (OSD) and telemetry radios.
     * 
     * @return Null-terminated string containing 4-character mode abbreviation (e.g., "STAB")
     * 
     * @note Abbreviation should be unique and recognizable to pilots
     * 
     * Source: /ArduSub/mode.h:122
     */
    virtual const char *name4() const = 0;

    /**
     * @brief Get unique mode number identifier
     * 
     * @details Pure virtual method returning the standardized numeric identifier
     *          for this flight mode. Mode numbers are consistent across the
     *          ArduPilot ecosystem and used for MAVLink communication, parameter
     *          storage, and ground control station integration.
     * 
     * @return Mode::Number enum value uniquely identifying this mode
     * 
     * @note Mode numbers are standardized and should not be changed arbitrarily
     * 
     * Source: /ArduSub/mode.h:125
     */
    virtual Mode::Number number() const = 0;
  
    /**
     * @brief Convert pilot RC input to desired angular rates
     * 
     * @details Processes raw RC channel inputs and converts them to desired angular
     *          rates for the attitude control system. Applies expo curves, scaling,
     *          and dead zone processing to provide smooth and responsive control feel
     *          appropriate for underwater vehicle operations.
     * 
     * The conversion process:
     * - Applies configured exponential curves for smooth control response
     * - Scales inputs according to maximum rate parameters
     * - Processes dead zones to eliminate stick jitter
     * - Compensates for RC transmitter trim and calibration
     * 
     * @param[in]  roll_in    Raw roll channel input (-4500 to 4500)
     * @param[in]  pitch_in   Raw pitch channel input (-4500 to 4500)  
     * @param[in]  yaw_in     Raw yaw channel input (-4500 to 4500)
     * @param[out] roll_out   Desired roll rate in degrees/second
     * @param[out] pitch_out  Desired pitch rate in degrees/second
     * @param[out] yaw_out    Desired yaw rate in degrees/second
     * 
     * @note Input range is in ArduPilot's standard RC units (typically -4500 to 4500)
     * @note Output rates are limited by ACRO_RP_P and ACRO_YAW_P parameters
     * 
     * @warning Invalid input values will be clamped to safe ranges automatically
     * 
     * Source: /ArduSub/mode.h:128
     */
    void get_pilot_desired_angle_rates(int16_t roll_in, int16_t pitch_in, int16_t yaw_in, float &roll_out, float &pitch_out, float &yaw_out);


protected:

    /**
     * @brief Execute autopilot-specific control logic
     * 
     * @details Virtual method for implementing autonomous control algorithms
     *          in autopilot modes. Default implementation is empty - derived
     *          autonomous modes override this to implement their specific
     *          navigation and control behaviors.
     * 
     * Typical autopilot functions:
     * - Process navigation waypoints
     * - Execute mission commands
     * - Update guidance targets
     * - Monitor mission progress
     * - Handle autonomous state transitions
     * 
     * @note Only called by autopilot modes - manual modes leave this empty
     * 
     * Source: /ArduSub/mode.h:134
     */
    virtual void run_autopilot() {}

    /**
     * @brief Check if vehicle is disarmed or has landed
     * 
     * @details Helper function to determine vehicle state for mode logic
     *          decisions. For submarines, "landed" typically means positioned
     *          on the seafloor or at the surface in a stable configuration.
     * 
     * @return true if motors are disarmed or vehicle has completed landing
     * @return false if vehicle is armed and operational
     * 
     * @note Used by modes to modify behavior based on vehicle operational state
     * 
     * Source: /ArduSub/mode.h:137
     */
    bool is_disarmed_or_landed() const;

    /**
     * @brief Execute horizontal position control during landing sequence
     * 
     * @details Implements horizontal position control algorithms for modes that
     *          support controlled landing or positioning operations. For submarines,
     *          this typically manages horizontal position hold during surface
     *          operations or seafloor approach procedures.
     * 
     * Control features:
     * - GPS position hold for surface operations
     * - Dead reckoning for underwater positioning
     * - Wind/current compensation when available
     * - Smooth control transitions during landing phases
     * 
     * @note Only relevant for modes that implement landing sequences
     * 
     * @warning Requires valid position estimates for proper operation
     * 
     * Source: /ArduSub/mode.h:141
     */
    void land_run_horizontal_control();
    
    /**
     * @brief Execute vertical control during landing sequence
     * 
     * @details Implements vertical control algorithms for controlled descent
     *          and landing operations. For submarines, manages depth control
     *          during surface approach or seafloor landing procedures.
     * 
     * Control features:
     * - Controlled descent rate limiting
     * - Landing detection and touchdown handling
     * - Emergency abort capability
     * - Smooth control transitions during descent
     * 
     * @param[in] pause_descent Optional parameter to temporarily halt descent
     * 
     * @note pause_descent allows external systems to pause landing for safety
     * 
     * @warning Requires valid depth sensing for safe operation
     * 
     * Source: /ArduSub/mode.h:142
     */
    void land_run_vertical_control(bool pause_descent = false);

    /**
     * @name Vehicle Subsystem References
     * @brief Protected references to core vehicle subsystems for mode implementations
     * 
     * @details These references provide direct access to vehicle subsystems without
     *          the overhead of function calls or global lookups. All references are
     *          initialized during mode construction and remain valid throughout
     *          the mode's lifetime.
     * 
     * @note These are convenience references to reduce code complexity during
     *       the conversion from global variables to object-oriented design
     * 
     * @{
     */
    
    Parameters &g;                          ///< Primary parameter set for vehicle configuration
    ParametersG2 &g2;                       ///< Secondary parameter set for advanced features
    AP_InertialNav &inertial_nav;           ///< Inertial navigation system for position/velocity estimation
    AP_AHRS &ahrs;                          ///< Attitude and heading reference system for orientation
    AP_Motors6DOF &motors;                  ///< 6-DOF motor control system for submarine propulsion
    RC_Channel *&channel_roll;              ///< RC input channel for roll control
    RC_Channel *&channel_pitch;             ///< RC input channel for pitch control  
    RC_Channel *&channel_throttle;          ///< RC input channel for vertical throttle/depth control
    RC_Channel *&channel_yaw;               ///< RC input channel for yaw control
    RC_Channel *&channel_forward;           ///< RC input channel for forward/backward movement
    RC_Channel *&channel_lateral;           ///< RC input channel for lateral (left/right) movement
    AC_PosControl *position_control;        ///< Position controller for 3D position management
    AC_AttitudeControl_Sub *attitude_control; ///< Submarine-specific attitude controller
    // TODO: channels - Additional RC channels may be added for auxiliary functions
    float &G_Dt;                           ///< Main loop delta time for control calculations
    
    /** @} */

public:

    /**
     * @name Pass-Through Utility Functions
     * @brief Convenience functions to reduce code complexity during system conversion
     * 
     * @details These functions provide access to commonly used vehicle operations
     *          without requiring complex object navigation. They are temporary
     *          conveniences during the transition to object-oriented design.
     * 
     * @note These functions are candidates for integration into the Mode base class
     *       in future architectural improvements
     * 
     * @{
     */
    
    /**
     * @brief Request flight mode change
     * 
     * @details Requests a change to the specified flight mode with safety validation
     *          and proper state management. The mode change will be processed by
     *          the vehicle's mode manager with appropriate safety checks.
     * 
     * Mode change process:
     * - Validates target mode availability and prerequisites
     * - Performs safety checks (GPS, sensors, arming state)
     * - Calls current mode exit procedures
     * - Initializes new mode via init() method
     * - Updates telemetry and logging
     * 
     * @param[in] mode   Target mode number to transition to
     * @param[in] reason Reason code for mode change (logging and telemetry)
     * 
     * @return true if mode change was successful
     * @return false if mode change was rejected or failed
     * 
     * @note Mode changes may be rejected due to safety conditions or sensor requirements
     * 
     * @warning Failed mode changes leave the vehicle in the previous mode
     * 
     * Source: /ArduSub/mode.h:170
     */
    bool set_mode(Mode::Number mode, ModeReason reason);
    
    /**
     * @brief Get ground control system interface
     * 
     * @details Returns a reference to the submarine-specific ground control system
     *          interface for MAVLink communication, telemetry, and parameter management.
     * 
     * @return Reference to GCS_Sub object for communication operations
     * 
     * @note Provides access to MAVLink messaging, parameter updates, and telemetry streaming
     * 
     * Source: /ArduSub/mode.h:171
     */
    GCS_Sub &gcs();

    /** @} End pass-through functions */
};

/**
 * @brief Manual flight mode - direct motor control with no stabilization
 * 
 * @details ModeManual provides direct pass-through control from pilot inputs
 *          to motor outputs with no stabilization assistance. This mode gives
 *          the pilot complete control authority and is primarily used for:
 * 
 * - Advanced piloting and precise maneuvering
 * - Emergency situations when stabilization systems fail
 * - Testing and troubleshooting motor and thruster systems
 * - Training experienced pilots on vehicle dynamics
 * 
 * Control characteristics:
 * - Direct RC input mapping to motor outputs
 * - No attitude stabilization or assistance
 * - No depth hold or position control
 * - Immediate response to all pilot inputs
 * - Maximum control authority and responsiveness
 * 
 * @warning This mode requires skilled piloting as there is no computer assistance
 *          for vehicle stability or position control
 * 
 * @note Manual mode can be used in any sensor condition and does not require
 *       GPS or depth sensors for operation
 * 
 * Source: /ArduSub/mode.h:176-194
 */
class ModeManual : public Mode
{

public:
    /**
     * @brief Inherit base class constructor
     * 
     * @details Uses the base Mode constructor to initialize common subsystem
     *          references and vehicle state. No manual mode-specific initialization
     *          is required beyond the base class setup.
     * 
     * Source: /ArduSub/mode.h:181
     */
    using Mode::Mode;
    
    /**
     * @brief Execute manual mode control logic
     * 
     * @details Implements direct pass-through control from RC inputs to motor
     *          outputs without any stabilization or assistance. Processes all
     *          six degrees of freedom (roll, pitch, yaw, forward, lateral, vertical)
     *          and maps them directly to the 6DOF motor mixing system.
     * 
     * @note Called at main loop rate (typically 50-400Hz) for responsive control
     * 
     * Source: /ArduSub/mode.h:182
     */
    virtual void run() override;
    
    /**
     * @brief Initialize manual mode systems
     * 
     * @details Performs minimal initialization for manual mode operation.
     *          Sets up direct input processing and disables any autonomous
     *          control systems that might interfere with manual operation.
     * 
     * @param[in] ignore_checks Safety check override flag (unused in manual mode)
     * 
     * @return true Always successful - manual mode has minimal requirements
     * 
     * Source: /ArduSub/mode.h:183
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - not required for manual mode
     * 
     * @return false Manual mode operates without GPS dependency
     * 
     * Source: /ArduSub/mode.h:184
     */
    bool requires_GPS() const override { return false; }
    
    /**
     * @brief Altitude sensor requirement check - not required for manual mode
     * 
     * @return false Manual mode operates without depth/altitude sensors
     * 
     * Source: /ArduSub/mode.h:185
     */
    bool requires_altitude() const override { return false; }
    
    /**
     * @brief Arming permission check - always allows arming
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Manual mode always permits vehicle arming
     * 
     * Source: /ArduSub/mode.h:186
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - manual mode is not autopilot
     * 
     * @return false Manual mode requires active pilot control
     * 
     * Source: /ArduSub/mode.h:187
     */
    bool is_autopilot() const override { return false; }

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "MANUAL" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:191
     */
    const char *name() const override { return "MANUAL"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "MANU" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:192
     */
    const char *name4() const override { return "MANU"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::MANUAL Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:193
     */
    Mode::Number number() const override { return Mode::Number::MANUAL; }
};


/**
 * @brief Acrobatic flight mode - angular rate control with manual depth
 * 
 * @details ModeAcro provides body-frame angular rate control with manual depth
 *          control, designed for advanced underwater maneuvering and acrobatic
 *          flight. This mode allows pilots to command specific rotation rates
 *          while maintaining direct control over depth and translation.
 * 
 * Key characteristics:
 * - Direct angular rate control (degrees/second) for all rotation axes
 * - Manual depth/throttle control without altitude hold
 * - Body-frame control for intuitive maneuvering
 * - Configurable maximum rate limits for safety
 * - Immediate response to pilot inputs with rate stabilization
 * 
 * Control mapping:
 * - Roll/Pitch stick: Desired angular rates in body frame
 * - Yaw stick: Desired yaw rate around vehicle Z-axis
 * - Throttle: Direct depth/vertical control
 * - Forward/Lateral: Direct translational movement
 * 
 * @note Acro mode provides rate stabilization but no attitude hold -
 *       sticks must return to center to stop rotation
 * 
 * @warning Requires pilot experience as vehicle will continue rotating
 *          until opposite inputs are applied
 * 
 * Source: /ArduSub/mode.h:254-275
 */
class ModeAcro : public Mode
{

public:
    /**
     * @brief Inherit base class constructor
     * 
     * @details Uses the base Mode constructor for common initialization.
     *          Acro mode requires no additional construction beyond base class setup.
     * 
     * Source: /ArduSub/mode.h:259
     */
    using Mode::Mode;

    /**
     * @brief Execute acrobatic mode control logic
     * 
     * @details Implements angular rate control by processing pilot inputs and
     *          converting them to desired rotation rates. Integrates with the
     *          attitude control system to achieve commanded rates while allowing
     *          manual control of depth and translation.
     * 
     * Control flow:
     * - Process RC inputs and apply rate scaling
     * - Convert stick positions to desired angular rates
     * - Apply rate limits and exponential curves
     * - Send rate targets to attitude control system
     * - Process manual depth and translation inputs
     * 
     * @note Called at main loop rate for responsive rate control
     * 
     * Source: /ArduSub/mode.h:261
     */
    virtual void run() override;

    /**
     * @brief Initialize acrobatic mode control systems
     * 
     * @details Sets up the attitude control system for rate control mode
     *          and initializes rate targets to zero for safe mode entry.
     *          Configures control parameters for acrobatic flight behavior.
     * 
     * @param[in] ignore_checks Safety check override (minimal checks in acro mode)
     * 
     * @return true Always successful - acro mode has minimal sensor requirements
     * 
     * Source: /ArduSub/mode.h:263
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - not required for acro mode
     * 
     * @return false Acro mode operates using only IMU for rate control
     * 
     * Source: /ArduSub/mode.h:264
     */
    bool requires_GPS() const override { return false; }
    
    /**
     * @brief Altitude sensor requirement check - not required for acro mode
     * 
     * @return false Acro mode uses manual depth control without sensor feedback
     * 
     * Source: /ArduSub/mode.h:265
     */
    bool requires_altitude() const override { return false; }
    
    /**
     * @brief Arming permission check - allows arming for acrobatic flight
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Acro mode permits vehicle arming for flight operations
     * 
     * Source: /ArduSub/mode.h:266
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - acro requires active pilot control
     * 
     * @return false Acro mode requires continuous pilot input for operation
     * 
     * Source: /ArduSub/mode.h:267
     */
    bool is_autopilot() const override { return false; }

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "ACRO" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:271  
     */
    const char *name() const override { return "ACRO"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "ACRO" Four-character abbreviation (same as full name)
     * 
     * Source: /ArduSub/mode.h:272
     */
    const char *name4() const override { return "ACRO"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::ACRO Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:273
     */
    Mode::Number number() const override { return Mode::Number::ACRO; }
};


/**
 * @brief Stabilized flight mode - attitude stabilization with manual depth control
 * 
 * @details ModeStabilize provides attitude stabilization while maintaining manual
 *          control over depth and throttle. This is the most commonly used flight
 *          mode for general underwater operations, offering a balance between
 *          stability assistance and pilot control authority.
 * 
 * Key features:
 * - Attitude stabilization maintains level flight when sticks are centered
 * - Manual depth control for precise vertical positioning
 * - Self-leveling behavior when pilot releases attitude controls
 * - Configurable attitude limits to prevent excessive tilting
 * - Immediate response to pilot inputs with stability assistance
 * 
 * Control behavior:
 * - Roll/Pitch sticks: Command attitude angles (self-leveling when centered)
 * - Yaw stick: Command yaw rate with optional yaw hold when centered
 * - Throttle: Manual depth/vertical control
 * - Forward/Lateral: Direct translational movement
 * 
 * @note This mode provides the ideal combination of stability and control
 *       for most underwater operations and pilot skill levels
 * 
 * @warning Requires functioning IMU and attitude estimation system for
 *          proper stabilization behavior
 * 
 * Source: /ArduSub/mode.h:343-361
 */
class ModeStabilize : public Mode
{

public:
    /**
     * @brief Inherit base class constructor
     * 
     * @details Uses the base Mode constructor for standard initialization.
     *          Stabilize mode requires no special construction beyond base setup.
     * 
     * Source: /ArduSub/mode.h:348
     */
    using Mode::Mode;

    /**
     * @brief Execute stabilized flight control logic
     * 
     * @details Implements attitude stabilization by processing pilot inputs and
     *          converting them to attitude targets. Integrates with the attitude
     *          control system to maintain stable flight while allowing pilot
     *          override and manual depth control.
     * 
     * Control algorithm:
     * - Read and scale pilot attitude inputs
     * - Convert stick positions to attitude angle targets
     * - Apply attitude limits and expo curves for smooth response
     * - Send attitude targets to attitude control system
     * - Process manual depth and translation commands
     * - Update motor outputs through control system integration
     * 
     * @note Called at main loop rate for responsive attitude control
     * 
     * Source: /ArduSub/mode.h:350
     */
    virtual void run() override;

    /**
     * @brief Initialize stabilize mode control systems
     * 
     * @details Sets up attitude control system for angle control mode and
     *          initializes attitude targets to current vehicle attitude for
     *          smooth mode entry. Validates IMU health for stabilization.
     * 
     * @param[in] ignore_checks Skip sensor validation if true (emergency use)
     * 
     * @return true If IMU is healthy and attitude control system is ready
     * @return false If attitude estimation is unavailable or unhealthy
     * 
     * Source: /ArduSub/mode.h:352
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - not required for stabilize mode
     * 
     * @return false Stabilize mode operates using only IMU for attitude control
     * 
     * Source: /ArduSub/mode.h:353
     */
    bool requires_GPS() const override { return false; }
    
    /**
     * @brief Altitude sensor requirement check - not required for stabilize
     * 
     * @return false Stabilize mode uses manual depth control without automation
     * 
     * Source: /ArduSub/mode.h:354
     */
    bool requires_altitude() const override { return false; }
    
    /**
     * @brief Arming permission check - allows arming for stabilized flight
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Stabilize mode permits vehicle arming with attitude assistance
     * 
     * Source: /ArduSub/mode.h:355
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - stabilize requires pilot input
     * 
     * @return false Stabilize mode provides assistance but requires pilot control
     * 
     * Source: /ArduSub/mode.h:356
     */
    bool is_autopilot() const override { return false; }

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "STABILIZE" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:360
     */
    const char *name() const override { return "STABILIZE"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "STAB" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:361
     */
    const char *name4() const override { return "STAB"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::STABILIZE Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:362
     */
    Mode::Number number() const override { return Mode::Number::STABILIZE; }
};


/**
 * @brief Altitude hold mode - attitude stabilization with automatic depth control
 * 
 * @details ModeAlthold extends stabilize mode by adding automatic depth control,
 *          maintaining the vehicle at a target depth while providing attitude
 *          stabilization. This mode is essential for underwater operations
 *          requiring precise depth control and hands-off depth management.
 * 
 * Key capabilities:
 * - Automatic depth hold using pressure sensor or GPS altitude
 * - Attitude stabilization for level flight
 * - Pilot-adjustable depth target via throttle stick
 * - Depth change rate limiting for smooth transitions
 * - Integration with position control system for 3D stability
 * 
 * Control behavior:
 * - Roll/Pitch sticks: Attitude angle commands with stabilization
 * - Yaw stick: Yaw rate command with optional heading hold
 * - Throttle stick: Depth target adjustment (center = hold current depth)
 * - Forward/Lateral: Direct translational movement commands
 * 
 * Depth control features:
 * - Automatic compensation for water density changes
 * - Configurable depth change rates and limits
 * - Emergency surface capability on sensor failure
 * - Integration with terrain following for seafloor operations
 * 
 * @note This mode is fundamental for most autonomous underwater operations
 *       and serves as the base class for more advanced position-holding modes
 * 
 * @warning Requires functioning depth sensor (barometer) or GPS altitude
 *          for safe automatic depth control
 * 
 * Source: /ArduSub/mode.h:429-454
 */
class ModeAlthold : public Mode
{

public:
    /**
     * @brief Inherit base class constructor
     * 
     * @details Uses the base Mode constructor and adds altitude control
     *          initialization. Sets up position control system integration
     *          for depth management.
     * 
     * Source: /ArduSub/mode.h:434
     */
    using Mode::Mode;

    /**
     * @brief Execute altitude hold control logic
     * 
     * @details Implements combined attitude stabilization and automatic depth
     *          control. Coordinates between attitude control and position control
     *          systems to maintain both stable flight attitude and precise depth.
     * 
     * Control sequence:
     * - Execute pre-processing setup (run_pre)
     * - Process attitude control inputs and stabilization
     * - Update depth control targets and execute depth controller
     * - Coordinate motor outputs between attitude and depth systems
     * - Execute post-processing cleanup (run_post)
     * 
     * @note Called at main loop rate for responsive depth and attitude control
     * 
     * Source: /ArduSub/mode.h:436
     */
    virtual void run() override;

    /**
     * @brief Initialize altitude hold mode systems
     * 
     * @details Sets up both attitude control and position control systems
     *          for altitude hold operation. Validates sensor health and
     *          initializes depth target to current vehicle depth.
     * 
     * Initialization tasks:
     * - Validate depth sensor availability and health
     * - Initialize attitude control system for angle mode
     * - Set up position controller for depth axis control
     * - Set initial depth target to current depth
     * - Configure depth control parameters and limits
     * 
     * @param[in] ignore_checks Skip sensor validation if true (emergency mode)
     * 
     * @return true If attitude and depth sensors are healthy and ready
     * @return false If required sensors are unavailable or failed
     * 
     * Source: /ArduSub/mode.h:438
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - not required for altitude hold
     * 
     * @return false Altitude hold uses barometer/depth sensor, not GPS
     * 
     * Source: /ArduSub/mode.h:439
     */
    bool requires_GPS() const override { return false; }
    
    /**
     * @brief Altitude sensor requirement check - required for automatic depth control
     * 
     * @return true Altitude hold mode requires barometer or depth sensor
     * 
     * Source: /ArduSub/mode.h:440
     */
    bool requires_altitude() const override { return true; }
    
    /**
     * @brief Arming permission check - allows arming with depth assistance
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Altitude hold permits arming with automatic depth control
     * 
     * Source: /ArduSub/mode.h:441
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - provides depth automation but requires pilot
     * 
     * @return false Altitude hold assists pilot but requires active control
     * 
     * Source: /ArduSub/mode.h:442
     */
    bool is_autopilot() const override { return false; }
    
    /**
     * @brief Execute depth control algorithm
     * 
     * @details Implements the core depth control functionality, processing
     *          pilot depth commands and maintaining automatic depth hold.
     *          Integrates with position control system for smooth depth changes.
     * 
     * Depth control features:
     * - Process throttle stick for depth target adjustment
     * - Apply configurable depth change rates and limits
     * - Monitor depth sensor health and accuracy
     * - Execute PID control for depth hold precision
     * - Handle emergency ascent on sensor failure
     * 
     * @note Called from run() method as part of main control loop
     * 
     * @warning Depth control failure triggers emergency surface procedures
     * 
     * Source: /ArduSub/mode.h:443
     */
    void control_depth();

protected:

    /**
     * @brief Pre-processing setup for altitude hold mode
     * 
     * @details Performs setup tasks before main control loop execution,
     *          including sensor health checks, target validation, and
     *          control system preparation.
     * 
     * Pre-processing tasks:
     * - Validate sensor health and availability
     * - Update control system references and targets
     * - Prepare attitude and position control systems
     * - Initialize safety monitoring systems
     * 
     * @note Called at the beginning of each run() cycle
     * 
     * Source: /ArduSub/mode.h:447
     */
    void run_pre();
    
    /**
     * @brief Post-processing cleanup for altitude hold mode
     * 
     * @details Performs cleanup tasks after main control loop execution,
     *          including output coordination, telemetry updates, and
     *          system state maintenance.
     * 
     * Post-processing tasks:
     * - Coordinate motor outputs between control systems
     * - Update telemetry and logging data
     * - Monitor system performance and health
     * - Maintain mode state consistency
     * 
     * @note Called at the end of each run() cycle
     * 
     * Source: /ArduSub/mode.h:448
     */
    void run_post();

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "ALT_HOLD" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:450
     */
    const char *name() const override { return "ALT_HOLD"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "ALTH" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:451
     */
    const char *name4() const override { return "ALTH"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::ALT_HOLD Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:452
     */
    Mode::Number number() const override { return Mode::Number::ALT_HOLD; }
};


/**
 * @brief Surface tracking mode - maintain constant distance above seafloor
 * 
 * @details ModeSurftrak extends altitude hold to provide seafloor tracking
 *          capability, maintaining a constant distance above the bottom using
 *          rangefinder sensors. This mode is essential for underwater survey
 *          operations, seafloor inspection, and terrain-following missions.
 * 
 * Key features:
 * - Constant altitude above seafloor using rangefinder feedback
 * - Automatic terrain following for complex underwater topography
 * - Pilot override capability for manual distance adjustment
 * - Seamless transition between absolute depth and relative tracking
 * - Integration with mission planning for automated survey operations
 * 
 * Control behavior:
 * - Maintains configured distance above detected seafloor
 * - Follows terrain contours automatically during horizontal movement
 * - Allows pilot adjustment of tracking distance via throttle input
 * - Reverts to absolute depth control when rangefinder unavailable
 * - Provides smooth transitions between tracking and depth hold modes
 * 
 * Safety features:
 * - Automatic fallback to altitude hold on rangefinder failure
 * - Configurable minimum and maximum tracking distances
 * - Emergency ascent capability on sensor anomalies
 * - Pilot override detection and smooth re-engagement
 * 
 * @note Requires functioning downward-facing rangefinder for operation
 * 
 * @warning Rangefinder limitations (range, beam width, surface reflectivity)
 *          affect tracking performance and safety margins
 * 
 * Source: /ArduSub/mode.h:589-621
 */
class ModeSurftrak : public ModeAlthold
{

public:
    /**
     * @brief Constructor with surface tracking initialization
     * 
     * @details Initializes surface tracking specific parameters and state
     *          variables. Sets up rangefinder integration and tracking
     *          control parameters for seafloor following operations.
     * 
     * Initialization includes:
     * - Default tracking distance configuration
     * - Pilot override state initialization
     * - Rangefinder integration setup
     * - Safety parameter validation
     * 
     * Source: /ArduSub/mode.h:594
     */
    ModeSurftrak();

    /**
     * @brief Execute surface tracking control logic
     * 
     * @details Extends altitude hold functionality with rangefinder-based
     *          terrain following. Coordinates between absolute depth control
     *          and relative tracking based on sensor availability and pilot input.
     * 
     * Control algorithm:
     * - Read rangefinder distance measurements
     * - Calculate desired depth based on tracking target and terrain
     * - Detect pilot override attempts and manage control transitions
     * - Execute terrain following with smooth depth adjustments
     * - Monitor rangefinder health and implement fallback strategies
     * 
     * @note Inherits attitude stabilization from ModeAlthold base class
     * 
     * Source: /ArduSub/mode.h:596
     */
    void run() override;

    /**
     * @brief Initialize surface tracking mode systems
     * 
     * @details Extends altitude hold initialization with rangefinder validation
     *          and surface tracking setup. Validates sensor availability and
     *          initializes tracking parameters for safe operation.
     * 
     * Additional initialization:
     * - Validate rangefinder sensor health and calibration
     * - Initialize tracking distance to configured default
     * - Set up terrain following control parameters
     * - Configure pilot override detection thresholds
     * - Establish safety limits and emergency procedures
     * 
     * @param[in] ignore_checks Skip sensor validation if true (emergency use)
     * 
     * @return true If rangefinder and depth sensors are healthy and ready
     * @return false If required sensors are unavailable or failed
     * 
     * Source: /ArduSub/mode.h:598
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief Get current rangefinder tracking target distance
     * 
     * @details Returns the currently configured distance above seafloor
     *          that the vehicle is attempting to maintain. Used for telemetry,
     *          logging, and ground control station display.
     * 
     * @return Current tracking target distance in centimeters above seafloor
     * 
     * @note Value reflects pilot adjustments and automatic scaling
     * 
     * @warning Compiler warning if return value is not used (WARN_IF_UNUSED)
     * 
     * Source: /ArduSub/mode.h:600
     */
    float get_rangefinder_target_cm() const WARN_IF_UNUSED { return rangefinder_target_cm; }
    
    /**
     * @brief Set new rangefinder tracking target distance
     * 
     * @details Updates the desired distance above seafloor for tracking
     *          operations. Validates the target against safety limits and
     *          sensor capabilities before accepting the change.
     * 
     * Validation checks:
     * - Minimum tracking distance (safety clearance)
     * - Maximum tracking distance (sensor range limits)
     * - Rate limiting for smooth target changes
     * - Rangefinder capability and current measurement validity
     * 
     * @param[in] target_cm Desired tracking distance in centimeters
     * 
     * @return true If target is valid and has been accepted
     * @return false If target is invalid or outside safety limits
     * 
     * @note Target changes are applied gradually to avoid abrupt depth changes
     * 
     * Source: /ArduSub/mode.h:601
     */
    bool set_rangefinder_target_cm(float target_cm);

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "SURFTRAK" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:605
     */
    const char *name() const override { return "SURFTRAK"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "STRK" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:606
     */
    const char *name4() const override { return "STRK"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::SURFTRAK Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:607
     */
    Mode::Number number() const override { return Mode::Number::SURFTRAK; }

private:

    /**
     * @brief Reset surface tracking control state
     * 
     * @details Resets all surface tracking state variables to safe defaults,
     *          typically called during mode initialization or after pilot
     *          override situations. Ensures clean state for tracking restart.
     * 
     * Reset operations:
     * - Clear pilot override flags and saved positions
     * - Reset tracking target to configured default
     * - Clear rangefinder measurement history
     * - Initialize control integrators and filters
     * 
     * @note Called automatically during init() and pilot control transitions
     * 
     * Source: /ArduSub/mode.h:611
     */
    void reset();
    
    /**
     * @brief Execute rangefinder-based distance control
     * 
     * @details Implements the core surface tracking algorithm using rangefinder
     *          measurements to maintain constant distance above the seafloor.
     *          Handles measurement filtering, control calculations, and safety limits.
     * 
     * Control algorithm:
     * - Filter and validate rangefinder measurements
     * - Calculate depth target based on terrain and desired tracking distance
     * - Apply control smoothing and rate limiting
     * - Monitor measurement quality and implement fallback strategies
     * - Coordinate with depth control system for smooth operation
     * 
     * @note Called from run() method as part of main tracking control loop
     * 
     * Source: /ArduSub/mode.h:612
     */
    void control_range();
    
    /**
     * @brief Update surface reference for tracking calculations
     * 
     * @details Maintains an estimate of the local surface reference level
     *          for improved tracking accuracy. Accounts for water level changes,
     *          vehicle drift, and measurement reference consistency.
     * 
     * Update process:
     * - Integrate rangefinder and depth measurements
     * - Filter surface level estimates over time
     * - Detect and compensate for reference changes
     * - Provide consistent tracking reference for control algorithms
     * 
     * @note Called periodically to maintain tracking accuracy
     * 
     * Source: /ArduSub/mode.h:613
     */
    void update_surface_offset();

    /**
     * @name Surface Tracking State Variables
     * @brief Private state variables for surface tracking operation
     * @{
     */
    
    float rangefinder_target_cm;        ///< Desired distance above seafloor in centimeters
    bool pilot_in_control;              ///< Flag indicating pilot is manually adjusting altitude
    float pilot_control_start_z_cm;     ///< Depth when pilot took manual control for smooth transition
    
    /** @} */
};

/**
 * @brief Guided mode - external computer control via MAVLink commands
 * 
 * @details ModeGuided enables external systems (ground control stations,
 *          companion computers, or mission planners) to directly control
 *          the submarine through real-time MAVLink commands. This mode
 *          provides multiple control interfaces for different operation types.
 * 
 * Control modes supported:
 * - Position control: Navigate to specific 3D coordinates
 * - Velocity control: Command specific movement velocities
 * - Combined position/velocity: Hybrid control for smooth operations
 * - Attitude control: Direct attitude and climb rate commands
 * - Takeoff operations: Automated ascent to specified depth
 * 
 * Key features:
 * - Real-time external control integration
 * - Multiple simultaneous guidance interfaces
 * - Configurable operational limits and safety boundaries
 * - Automatic timeout handling for communication loss
 * - Seamless integration with autonomous navigation systems
 * 
 * Safety systems:
 * - Operational boundary enforcement (depth, horizontal range)
 * - Command timeout detection and fallback procedures
 * - Parameter validation and range checking
 * - Emergency mode transitions on guidance failure
 * 
 * @note This mode is essential for integration with external autonomy systems,
 *       computer vision algorithms, and advanced mission planning software
 * 
 * @warning Requires reliable communication link and external system validation
 *          as vehicle control is delegated to external commands
 * 
 * Source: /ArduSub/mode.h:673-764
 */
class ModeGuided : public Mode
{

public:
    /**
     * @brief Inherit base class constructor
     * 
     * @details Uses base Mode constructor and initializes guided mode
     *          specific state variables for external control integration.
     * 
     * Source: /ArduSub/mode.h:678
     */
    using Mode::Mode;

    /**
     * @brief Execute guided mode control logic
     * 
     * @details Coordinates between different guided control sub-modes based
     *          on the type of external commands received. Manages transitions
     *          between position, velocity, and attitude control modes.
     * 
     * Control dispatch:
     * - Determines active guidance sub-mode based on recent commands
     * - Executes appropriate control algorithm (position, velocity, angle, etc.)
     * - Monitors command timeouts and safety boundaries
     * - Updates control targets and motor outputs
     * - Handles mode transitions and fallback procedures
     * 
     * @note Called at main loop rate for responsive external control
     * 
     * Source: /ArduSub/mode.h:680
     */
    virtual void run() override;

    /**
     * @brief Initialize guided mode systems
     * 
     * @details Sets up guided mode for external control operation, validates
     *          sensor requirements, and initializes safety boundaries and
     *          communication monitoring systems.
     * 
     * Initialization tasks:
     * - Validate GPS and depth sensor availability
     * - Initialize position and attitude control systems
     * - Set up safety boundaries and operational limits
     * - Configure command timeout monitoring
     * - Initialize guidance state to safe defaults
     * 
     * @param[in] ignore_checks Skip sensor validation if true (emergency use)
     * 
     * @return true If GPS, altitude sensors are healthy and guidance ready
     * @return false If required sensors unavailable or initialization failed
     * 
     * Source: /ArduSub/mode.h:682
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - required for guided operations
     * 
     * @return true Guided mode requires GPS for external position commands
     * 
     * Source: /ArduSub/mode.h:683
     */
    bool requires_GPS() const override { return true; }
    
    /**
     * @brief Altitude sensor requirement check - required for depth control
     * 
     * @return true Guided mode requires depth sensors for 3D navigation
     * 
     * Source: /ArduSub/mode.h:684
     */
    bool requires_altitude() const override { return true; }
    
    /**
     * @brief Arming permission check - allows arming for external control
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Guided mode permits arming for autonomous operations
     * 
     * Source: /ArduSub/mode.h:685
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - guided mode is autonomous
     * 
     * @return true Guided mode provides autonomous control via external commands
     * 
     * Source: /ArduSub/mode.h:686
     */
    bool is_autopilot() const override { return true; }
    
    /**
     * @brief Guided mode check - accepts external guidance commands
     * 
     * @return true This mode specifically accepts guided control commands
     * 
     * Source: /ArduSub/mode.h:687
     */
    bool in_guided_mode() const override { return true; }
    
    /**
     * @brief Check if vehicle is within configured operational limits
     * 
     * @details Validates current vehicle position against configured safety
     *          boundaries including horizontal range, minimum depth, and
     *          maximum depth limits. Used for continuous safety monitoring.
     * 
     * Limit checks:
     * - Horizontal distance from guidance origin point
     * - Minimum depth boundary (surface protection)
     * - Maximum depth boundary (seafloor protection)
     * - Time-based operational limits
     * 
     * @return true If vehicle is within all configured safety boundaries
     * @return false If any operational limit has been exceeded
     * 
     * @note Limit violations trigger automatic safety responses
     * 
     * Source: /ArduSub/mode.h:688
     */
    bool guided_limit_check();
    
    /**
     * @brief Initialize guidance limits reference point and timer
     * 
     * @details Sets the reference position and time for operational limit
     *          monitoring. Called when entering guided mode or when
     *          updating operational boundaries.
     * 
     * Initialization:
     * - Record current vehicle position as limit reference
     * - Start operational timer for timeout monitoring
     * - Initialize limit violation tracking
     * - Set up boundary enforcement systems
     * 
     * @note Must be called before enabling operational limits
     * 
     * Source: /ArduSub/mode.h:689
     */
    void guided_limit_init_time_and_pos();
    
    /**
     * @brief Set vehicle attitude and climb rate targets
     * 
     * @details Commands the vehicle to achieve specific attitude (orientation)
     *          and vertical velocity. Used for direct attitude control from
     *          external systems requiring precise orientation control.
     * 
     * @param[in] q               Target attitude quaternion (world frame)
     * @param[in] climb_rate_cms  Desired climb rate in cm/s (positive = up)
     * @param[in] use_yaw_rate    Enable yaw rate control instead of heading
     * @param[in] yaw_rate_rads   Desired yaw rate in radians/second
     * 
     * @note Quaternion attitude provides full 3D orientation control
     * @warning Large attitude changes may cause instability underwater
     * 
     * Source: /ArduSub/mode.h:690
     */
    void guided_set_angle(const Quaternion &q, float climb_rate_cms, bool use_yaw_rate, float yaw_rate_rads);
    
    /**
     * @brief Set vehicle attitude with climb rate (simplified interface)
     * 
     * @details Simplified attitude command interface for external systems
     *          requiring basic attitude control without yaw rate specifications.
     * 
     * @param[in] q               Target attitude quaternion
     * @param[in] climb_rate_cms  Desired climb rate in cm/s
     * 
     * Source: /ArduSub/mode.h:691
     */
    void guided_set_angle(const Quaternion&, float);
    
    /**
     * @brief Configure operational safety limits
     * 
     * @details Sets up safety boundaries for guided mode operations including
     *          timeout limits, depth restrictions, and horizontal range limits.
     *          These limits provide automatic protection against system failures.
     * 
     * @param[in] timeout_ms    Maximum time for guided operations (0 = unlimited)
     * @param[in] alt_min_cm    Minimum allowed depth in cm (surface limit)
     * @param[in] alt_max_cm    Maximum allowed depth in cm (seafloor limit)  
     * @param[in] horiz_max_cm  Maximum horizontal distance from origin in cm
     * 
     * @note Limits are enforced continuously during guided operations
     * @warning Limit violations trigger automatic safety mode transitions
     * 
     * Source: /ArduSub/mode.h:692
     */
    void guided_limit_set(uint32_t timeout_ms, float alt_min_cm, float alt_max_cm, float horiz_max_cm);
    
    /**
     * @brief Set destination with velocity constraint (basic interface)
     * 
     * @details Commands vehicle to navigate to specified position while
     *          respecting velocity constraints. Used for smooth trajectory
     *          following and precision positioning operations.
     * 
     * @param[in] destination  Target position in NED coordinates (cm)
     * @param[in] velocity     Desired velocity vector in NED (cm/s)
     * 
     * @return true If destination and velocity are valid and accepted
     * @return false If command parameters are invalid or out of range
     * 
     * Source: /ArduSub/mode.h:693
     */
    bool guided_set_destination_posvel(const Vector3f& destination, const Vector3f& velocity);
    
    /**
     * @brief Set destination with velocity and yaw control (full interface)
     * 
     * @details Advanced position/velocity command with complete yaw control
     *          options. Provides full 6-DOF control for complex maneuvering
     *          operations requiring precise orientation management.
     * 
     * @param[in] destination    Target position in NED coordinates (cm)
     * @param[in] velocity       Desired velocity vector in NED (cm/s)
     * @param[in] use_yaw        Enable specific yaw angle control
     * @param[in] yaw_cd         Target yaw angle in centidegrees
     * @param[in] use_yaw_rate   Enable yaw rate control instead of angle
     * @param[in] yaw_rate_cds   Desired yaw rate in centidegrees/second
     * @param[in] relative_yaw   Yaw angle relative to current heading
     * 
     * @return true If all command parameters are valid and accepted
     * @return false If command parameters are invalid or out of limits
     * 
     * Source: /ArduSub/mode.h:694
     */
    bool guided_set_destination_posvel(const Vector3f& destination, const Vector3f& velocity, bool use_yaw, float yaw_cd, bool use_yaw_rate, float yaw_rate_cds, bool relative_yaw);
    
    /**
     * @brief Set navigation destination (basic position command)
     * 
     * @details Commands vehicle to navigate to specified 3D position using
     *          default navigation algorithms and velocity profiles.
     * 
     * @param[in] destination  Target position in NED coordinates (cm)
     * 
     * @return true If destination is valid and within operational limits
     * @return false If destination is invalid or unreachable
     * 
     * Source: /ArduSub/mode.h:695
     */
    bool guided_set_destination(const Vector3f& destination);
    
    /**
     * @brief Set navigation destination from geographic location
     * 
     * @details Commands vehicle to navigate to specified GPS coordinates
     *          with automatic coordinate conversion and validation.
     * 
     * @param[in] location  Target GPS location (latitude, longitude, altitude)
     * 
     * @return true If location is valid and reachable
     * @return false If location is invalid or outside operational area
     * 
     * Source: /ArduSub/mode.h:696
     */
    bool guided_set_destination(const Location&);
    
    /**
     * @brief Set destination with yaw control (full position interface)
     * 
     * @details Position command with complete yaw control options for
     *          operations requiring specific orientation at the destination.
     * 
     * @param[in] destination    Target position in NED coordinates (cm)
     * @param[in] use_yaw        Enable specific yaw angle control
     * @param[in] yaw_cd         Target yaw angle in centidegrees
     * @param[in] use_yaw_rate   Enable yaw rate control
     * @param[in] yaw_rate_cds   Desired yaw rate in centidegrees/second
     * @param[in] relative_yaw   Yaw angle relative to current heading
     * 
     * @return true If destination and yaw parameters are valid
     * @return false If command parameters are invalid or out of range
     * 
     * Source: /ArduSub/mode.h:697
     */
    bool guided_set_destination(const Vector3f& destination, bool use_yaw, float yaw_cd, bool use_yaw_rate, float yaw_rate_cds, bool relative_yaw);
    
    /**
     * @brief Set velocity command (basic velocity control)
     * 
     * @details Commands vehicle to maintain specified velocity vector
     *          without specific destination. Used for continuous movement
     *          operations and dynamic trajectory following.
     * 
     * @param[in] velocity  Desired velocity vector in NED coordinates (cm/s)
     * 
     * @note Velocity commands continue until replaced or timed out
     * 
     * Source: /ArduSub/mode.h:698
     */
    void guided_set_velocity(const Vector3f& velocity);
    
    /**
     * @brief Set velocity with yaw control (full velocity interface)
     * 
     * @details Velocity command with complete yaw control for operations
     *          requiring specific orientation during movement.
     * 
     * @param[in] velocity       Desired velocity vector in NED (cm/s)
     * @param[in] use_yaw        Enable specific yaw angle control
     * @param[in] yaw_cd         Target yaw angle in centidegrees
     * @param[in] use_yaw_rate   Enable yaw rate control
     * @param[in] yaw_rate_cds   Desired yaw rate in centidegrees/second
     * @param[in] relative_yaw   Yaw angle relative to current heading
     * 
     * Source: /ArduSub/mode.h:699
     */
    void guided_set_velocity(const Vector3f& velocity, bool use_yaw, float yaw_cd, bool use_yaw_rate, float yaw_rate_cds, bool relative_yaw);
    
    /**
     * @brief Configure yaw control state and parameters
     * 
     * @details Sets up yaw control behavior for subsequent guided commands.
     *          Configures whether yaw control is active and how yaw targets
     *          are interpreted and executed.
     * 
     * @param[in] use_yaw        Enable/disable yaw control
     * @param[in] yaw_cd         Target yaw angle in centidegrees
     * @param[in] use_yaw_rate   Use yaw rate instead of angle control
     * @param[in] yaw_rate_cds   Target yaw rate in centidegrees/second
     * @param[in] relative_angle Yaw is relative to current heading
     * 
     * Source: /ArduSub/mode.h:700
     */
    void guided_set_yaw_state(bool use_yaw, float yaw_cd, bool use_yaw_rate, float yaw_rate_cds, bool relative_angle);
    
    /**
     * @brief Get current automatic yaw heading target
     * 
     * @details Returns the current yaw heading being commanded by the
     *          automatic yaw control system. Used for telemetry and
     *          coordination with other navigation systems.
     * 
     * @return Current automatic yaw heading in degrees
     * 
     * Source: /ArduSub/mode.h:701
     */
    float get_auto_heading();
    
    /**
     * @brief Clear all operational limits and restrictions
     * 
     * @details Removes all configured safety boundaries and operational
     *          limits, allowing unrestricted guided mode operation.
     *          Used for emergency operations or specialized missions.
     * 
     * @warning Clearing limits removes important safety protections
     * 
     * Source: /ArduSub/mode.h:702
     */
    void guided_limit_clear();
    
    /**
     * @brief Set automatic yaw control mode
     * 
     * @details Configures how the automatic yaw system behaves during
     *          guided operations. Different yaw modes provide different
     *          heading behaviors for various mission requirements.
     * 
     * @param[in] yaw_mode  Desired automatic yaw behavior mode
     * 
     * @note Yaw modes include: disabled, face destination, hold heading, etc.
     * 
     * Source: /ArduSub/mode.h:703
     */
    void set_auto_yaw_mode(autopilot_yaw_mode yaw_mode);

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "GUIDED" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:707
     */
    const char *name() const override { return "GUIDED"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "GUID" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:708
     */
    const char *name4() const override { return "GUID"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::GUIDED Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:709
     */
    Mode::Number number() const override { return Mode::Number::GUIDED; }

    /**
     * @brief Get default automatic yaw mode for current operation
     * 
     * @details Determines the appropriate automatic yaw behavior based
     *          on current guidance state and operation type. Different
     *          operations may require different default yaw behaviors.
     * 
     * @param[in] rtl  True if returning to launch (may affect yaw behavior)
     * 
     * @return Appropriate autopilot_yaw_mode for current operation
     * 
     * Source: /ArduSub/mode.h:711
     */
    autopilot_yaw_mode get_default_auto_yaw_mode(bool rtl) const;

private:
    /**
     * @name Guided Sub-Mode Control Functions
     * @brief Private methods implementing specific guided control algorithms
     * @{
     */
    
    /**
     * @brief Execute position control guidance algorithm
     * 
     * @details Implements position-based navigation control for guided
     *          waypoint following and precision positioning operations.
     * 
     * Source: /ArduSub/mode.h:714
     */
    void guided_pos_control_run();
    
    /**
     * @brief Execute velocity control guidance algorithm
     * 
     * @details Implements velocity-based control for continuous movement
     *          and dynamic trajectory following operations.
     * 
     * Source: /ArduSub/mode.h:715
     */
    void guided_vel_control_run();
    
    /**
     * @brief Execute combined position/velocity control algorithm
     * 
     * @details Implements hybrid control combining position targets with
     *          velocity constraints for smooth trajectory execution.
     * 
     * Source: /ArduSub/mode.h:716
     */
    void guided_posvel_control_run();
    
    /**
     * @brief Execute attitude control guidance algorithm
     * 
     * @details Implements direct attitude control for orientation-specific
     *          operations and advanced maneuvering requirements.
     * 
     * Source: /ArduSub/mode.h:717
     */
    void guided_angle_control_run();
    
    /**
     * @brief Execute takeoff guidance algorithm
     * 
     * @details Implements controlled ascent procedures for submarine
     *          surface operations and emergency ascent scenarios.
     * 
     * Source: /ArduSub/mode.h:718
     */
    void guided_takeoff_run();
    
    /**
     * @brief Initialize position control guidance mode
     * 
     * @details Sets up position control systems and targets for
     *          guided waypoint navigation operations.
     * 
     * Source: /ArduSub/mode.h:719
     */
    void guided_pos_control_start();
    
    /**
     * @brief Initialize velocity control guidance mode
     * 
     * @details Sets up velocity control systems for continuous
     *          movement and trajectory following operations.
     * 
     * Source: /ArduSub/mode.h:720
     */
    void guided_vel_control_start();
    
    /**
     * @brief Initialize combined position/velocity guidance mode
     * 
     * @details Sets up hybrid control systems for smooth trajectory
     *          execution with position and velocity constraints.
     * 
     * Source: /ArduSub/mode.h:721
     */
    void guided_posvel_control_start();
    
    /**
     * @brief Initialize attitude control guidance mode
     * 
     * @details Sets up attitude control systems for direct orientation
     *          control and advanced maneuvering operations.
     * 
     * Source: /ArduSub/mode.h:722
     */
    void guided_angle_control_start();
    
    /** @} */
};



/**
 * @brief Autonomous mode - fully automatic mission execution
 * 
 * @details ModeAuto extends guided mode to provide complete autonomous mission
 *          execution capabilities. It processes pre-loaded mission commands
 *          sequentially, implementing complex underwater survey patterns,
 *          inspection routes, and autonomous operations without pilot intervention.
 * 
 * Mission capabilities:
 * - Sequential waypoint navigation with 3D positioning
 * - Circular and spiral patterns for inspection operations
 * - Loitering at specific locations for data collection
 * - Terrain following and obstacle avoidance operations
 * - Region of Interest (ROI) tracking for payload control
 * - Emergency terrain recovery procedures
 * 
 * Key features:
 * - Mission command interpretation and execution
 * - Automatic state transitions between mission phases
 * - Integration with external navigation guidance systems
 * - Advanced yaw control for payload and sensor pointing
 * - Comprehensive mission monitoring and progress reporting
 * 
 * Mission command support:
 * - MAV_CMD_NAV_WAYPOINT: 3D navigation waypoints
 * - MAV_CMD_NAV_CIRCLE: Circular flight patterns
 * - MAV_CMD_NAV_LOITER: Position hold with optional timing
 * - MAV_CMD_NAV_ROI: Region of interest tracking
 * - MAV_CMD_DO_SET_HOME: Update home position
 * - Custom submarine-specific mission commands
 * 
 * @note Auto mode inherits all guided mode capabilities for external
 *       integration while adding pre-programmed mission execution
 * 
 * @warning Mission safety depends on proper waypoint validation and
 *          terrain database accuracy for underwater operations
 * 
 * Source: /ArduSub/mode.h:883-930
 */
class ModeAuto : public ModeGuided
{

public:
    /**
     * @brief Inherit guided mode constructor
     * 
     * @details Uses ModeGuided constructor to initialize both guided mode
     *          capabilities and autonomous mission execution systems.
     * 
     * Source: /ArduSub/mode.h:888
     */
    using ModeGuided::ModeGuided;

    /**
     * @brief Execute autonomous mission control logic
     * 
     * @details Coordinates mission command execution with inherited guided
     *          mode capabilities. Processes current mission command and
     *          manages transitions between different autonomous behaviors.
     * 
     * Mission execution flow:
     * - Check mission status and current command validity
     * - Determine active autonomous sub-mode (waypoint, circle, loiter, etc.)
     * - Execute appropriate autonomous control algorithm
     * - Monitor mission progress and completion criteria
     * - Handle mission command transitions and state updates
     * - Integrate with guidance systems for smooth operation
     * 
     * @note Inherits guided mode run() capabilities for external integration
     * 
     * Source: /ArduSub/mode.h:890
     */
    virtual void run() override;

    /**
     * @brief Initialize autonomous mode systems
     * 
     * @details Extends guided mode initialization with mission-specific
     *          setup including mission validation, command loading, and
     *          autonomous control system preparation.
     * 
     * Initialization tasks:
     * - Validate mission existence and command format
     * - Load current mission command and parameters
     * - Initialize autonomous navigation systems
     * - Set up mission progress monitoring
     * - Validate sensor requirements for mission execution
     * - Configure safety boundaries for autonomous operation
     * 
     * @param[in] ignore_checks Skip mission validation if true (emergency use)
     * 
     * @return true If mission is valid and autonomous systems are ready
     * @return false If mission is invalid or initialization failed
     * 
     * Source: /ArduSub/mode.h:892
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - required for autonomous navigation
     * 
     * @return true Auto mode requires GPS for waypoint navigation
     * 
     * Source: /ArduSub/mode.h:893
     */
    bool requires_GPS() const override { return true; }
    
    /**
     * @brief Altitude sensor requirement check - required for 3D navigation
     * 
     * @return true Auto mode requires depth sensors for autonomous depth control
     * 
     * Source: /ArduSub/mode.h:894
     */
    bool requires_altitude() const override { return true; }
    
    /**
     * @brief Arming permission check - allows arming for autonomous operations
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Auto mode permits arming for mission execution
     * 
     * Source: /ArduSub/mode.h:895
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - auto mode is fully autonomous
     * 
     * @return true Auto mode provides complete autonomous control
     * 
     * Source: /ArduSub/mode.h:896
     */
    bool is_autopilot() const override { return true; }
    
    /**
     * @brief Start autonomous loitering operation
     * 
     * @details Initiates position hold behavior at the current location
     *          or specified loiter point. Used for data collection,
     *          inspection operations, or mission timing requirements.
     * 
     * @return true If loiter was successfully initiated
     * @return false If loiter setup failed or position unavailable
     * 
     * Source: /ArduSub/mode.h:897
     */
    bool auto_loiter_start();
    
    /**
     * @brief Start autonomous waypoint navigation to 3D position
     * 
     * @details Initiates navigation to specified waypoint using advanced
     *          path planning and obstacle avoidance algorithms.
     * 
     * @param[in] destination  Target waypoint in NED coordinates (cm)
     * 
     * Source: /ArduSub/mode.h:898
     */
    void auto_wp_start(const Vector3f& destination);
    
    /**
     * @brief Start autonomous waypoint navigation to GPS location
     * 
     * @details Initiates navigation to specified GPS coordinates with
     *          automatic coordinate conversion and path planning.
     * 
     * @param[in] dest_loc  Target GPS location (lat, lon, alt)
     * 
     * Source: /ArduSub/mode.h:899
     */
    void auto_wp_start(const Location& dest_loc);
    
    /**
     * @brief Start autonomous circle pattern with edge approach
     * 
     * @details Initiates circular flight pattern by first navigating to
     *          the circle perimeter, then beginning circular motion.
     *          Used for inspection operations and survey patterns.
     * 
     * @param[in] circle_center  Center point of circular pattern
     * @param[in] radius_m       Circle radius in meters
     * @param[in] ccw_turn       True for counter-clockwise rotation
     * 
     * Source: /ArduSub/mode.h:900
     */
    void auto_circle_movetoedge_start(const Location &circle_center, float radius_m, bool ccw_turn);
    
    /**
     * @brief Start autonomous circular flight pattern
     * 
     * @details Begins circular motion around previously configured center
     *          and radius. Assumes vehicle is already positioned at circle edge.
     * 
     * Source: /ArduSub/mode.h:901
     */
    void auto_circle_start();
    
    /**
     * @brief Start autonomous navigation with external guidance
     * 
     * @details Enables integration with external navigation systems
     *          while maintaining autonomous operation capabilities.
     *          Used for computer vision navigation and AI-guided missions.
     * 
     * Source: /ArduSub/mode.h:902
     */
    void auto_nav_guided_start();
    
    /**
     * @brief Set automatic yaw to track Region of Interest (ROI)
     * 
     * @details Configures automatic yaw control to continuously point
     *          toward a specified geographic location. Used for payload
     *          pointing and sensor tracking operations.
     * 
     * @param[in] roi_location  Geographic location to track
     * 
     * Source: /ArduSub/mode.h:903
     */
    void set_auto_yaw_roi(const Location &roi_location);
    
    /**
     * @brief Set automatic yaw to specific heading with rate control
     * 
     * @details Commands automatic yaw system to achieve specific heading
     *          with configurable turn rate and direction preferences.
     * 
     * @param[in] angle_deg      Target heading in degrees
     * @param[in] turn_rate_dps  Maximum turn rate in degrees/second
     * @param[in] direction      Preferred turn direction (-1=left, 0=shortest, 1=right)
     * @param[in] relative_angle Heading relative to current position
     * 
     * Source: /ArduSub/mode.h:904
     */
    void set_auto_yaw_look_at_heading(float angle_deg, float turn_rate_dps, int8_t direction, uint8_t relative_angle);
    
    /**
     * @brief Set continuous yaw rate for spinning operations
     * 
     * @details Commands continuous yaw rotation at specified rate.
     *          Used for panoramic scanning, inspection operations,
     *          and specialized survey patterns.
     * 
     * @param[in] turn_rate_dps  Continuous yaw rate in degrees/second
     * 
     * Source: /ArduSub/mode.h:905
     */
    void set_yaw_rate(float turn_rate_dps);
    
    /**
     * @brief Start autonomous terrain recovery procedure
     * 
     * @details Initiates emergency terrain avoidance and recovery operations
     *          when vehicle approaches dangerous proximity to seafloor or
     *          obstacles. Implements safe ascent and repositioning algorithms.
     * 
     * @return true If terrain recovery was successfully initiated
     * @return false If recovery cannot be started or sensors unavailable
     * 
     * @warning Critical safety function - failure may result in collision
     * 
     * Source: /ArduSub/mode.h:906
     */
    bool auto_terrain_recover_start();

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "AUTO" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:910
     */
    const char *name() const override { return "AUTO"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "AUTO" Four-character abbreviation (same as full name)
     * 
     * Source: /ArduSub/mode.h:911
     */
    const char *name4() const override { return "AUTO"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::AUTO Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:912
     */
    Mode::Number number() const override { return Mode::Number::AUTO; }

private:
    /**
     * @name Autonomous Sub-Mode Execution Functions
     * @brief Private methods implementing specific autonomous behaviors
     * @{
     */
    
    /**
     * @brief Execute autonomous waypoint navigation
     * 
     * @details Implements waypoint-to-waypoint navigation with path
     *          planning, obstacle avoidance, and arrival detection.
     * 
     * Source: /ArduSub/mode.h:915
     */
    void auto_wp_run();
    
    /**
     * @brief Execute autonomous circular flight pattern
     * 
     * @details Implements circular motion control for inspection
     *          and survey operations with configurable radius and speed.
     * 
     * Source: /ArduSub/mode.h:916
     */
    void auto_circle_run();
    
    /**
     * @brief Execute autonomous navigation with external guidance
     * 
     * @details Implements integration with external navigation systems
     *          while maintaining autonomous safety and control.
     * 
     * Source: /ArduSub/mode.h:917
     */
    void auto_nav_guided_run();
    
    /**
     * @brief Execute autonomous loitering behavior
     * 
     * @details Implements position hold with optional timing and
     *          movement patterns for data collection operations.
     * 
     * Source: /ArduSub/mode.h:918
     */
    void auto_loiter_run();
    
    /**
     * @brief Execute autonomous terrain recovery procedure
     * 
     * @details Implements emergency terrain avoidance algorithms
     *          with safe ascent and repositioning behaviors.
     * 
     * Source: /ArduSub/mode.h:919
     */
    void auto_terrain_recover_run();
    
    /** @} */
};


/**
 * @brief Position hold mode - 3D position hold with manual override capability
 * 
 * @details ModePoshold extends altitude hold by adding horizontal position
 *          control, creating a complete 3D position hold system with pilot
 *          override capability. This mode is ideal for inspection operations,
 *          underwater photography, and precise positioning tasks.
 * 
 * Key capabilities:
 * - Automatic 3D position hold (North, East, Down)
 * - Pilot override for manual repositioning during hold
 * - GPS-based horizontal position control
 * - Automatic depth control from altitude hold base class
 * - Smooth transitions between automatic hold and pilot control
 * 
 * Control behavior:
 * - Sticks centered: Full 3D position hold using GPS and depth sensors
 * - Stick movement: Pilot override with smooth position updates
 * - Release sticks: Return to position hold at current location
 * - Seamless integration of horizontal and vertical control systems
 * 
 * Position hold features:
 * - Sub-meter position accuracy with GPS
 * - Wind/current compensation through velocity feedback
 * - Configurable deadband for pilot override sensitivity
 * - Automatic position update during pilot control phases
 * - Integration with advanced navigation algorithms
 * 
 * @note This mode provides the foundation for most autonomous underwater
 *       operations requiring precise 3D positioning capabilities
 * 
 * @warning Requires both GPS and depth sensors for full 3D control -
 *          sensor failures will degrade control authority
 * 
 * Source: /ArduSub/mode.h:1111-1144
 */
class ModePoshold : public ModeAlthold
{

public:
    /**
     * @brief Inherit altitude hold constructor
     * 
     * @details Uses ModeAlthold constructor to initialize depth control
     *          systems and extends with horizontal position control setup.
     * 
     * Source: /ArduSub/mode.h:1116
     */
    using ModeAlthold::ModeAlthold;

    /**
     * @brief Execute 3D position hold control logic
     * 
     * @details Extends altitude hold functionality with horizontal position
     *          control, coordinating between GPS-based position hold and
     *          pilot override capabilities for complete 3D control.
     * 
     * Control coordination:
     * - Execute inherited depth control from ModeAlthold
     * - Process horizontal position control and pilot overrides
     * - Coordinate between automatic position hold and manual repositioning
     * - Update position targets based on pilot input and hold requirements
     * - Manage smooth transitions between automatic and manual control modes
     * 
     * @note Integrates with altitude hold run() for complete 3D control
     * 
     * Source: /ArduSub/mode.h:1118
     */
    virtual void run() override;

    /**
     * @brief Initialize 3D position hold systems
     * 
     * @details Extends altitude hold initialization with GPS validation
     *          and horizontal position control setup. Validates all sensors
     *          required for complete 3D position hold operation.
     * 
     * Additional initialization:
     * - Validate GPS health and position accuracy
     * - Initialize horizontal position control system
     * - Set initial position hold target to current location
     * - Configure pilot override detection and deadband settings
     * - Set up position control gains and limits
     * - Validate integration between horizontal and vertical control
     * 
     * @param[in] ignore_checks Skip GPS validation if true (emergency use)
     * 
     * @return true If GPS, depth sensors healthy and 3D control ready
     * @return false If required sensors unavailable or initialization failed
     * 
     * Source: /ArduSub/mode.h:1120
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief GPS requirement check - required for horizontal position hold
     * 
     * @return true Position hold mode requires GPS for horizontal control
     * 
     * Source: /ArduSub/mode.h:1122
     */
    bool requires_GPS() const override { return true; }
    
    /**
     * @brief Altitude sensor requirement check - required for vertical control
     * 
     * @return true Position hold requires depth sensors for 3D control
     * 
     * Source: /ArduSub/mode.h:1123
     */
    bool requires_altitude() const override { return true; }
    
    /**
     * @brief Arming permission check - allows arming for position hold
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Position hold permits arming with 3D automatic control
     * 
     * Source: /ArduSub/mode.h:1124
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - position hold provides autonomous control
     * 
     * @return true Position hold provides autonomous 3D position control
     * 
     * Source: /ArduSub/mode.h:1125
     */
    bool is_autopilot() const override { return true; }

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "POSHOLD" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:1129
     */
    const char *name() const override { return "POSHOLD"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "POSH" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:1130
     */
    const char *name4() const override { return "POSH"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::POSHOLD Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:1131
     */
    Mode::Number number() const override { return Mode::Number::POSHOLD; }

private:

    /**
     * @brief Execute horizontal position control algorithm
     * 
     * @details Implements GPS-based horizontal position hold with pilot
     *          override detection and smooth position target updates.
     *          Coordinates with inherited depth control for complete 3D positioning.
     * 
     * Horizontal control features:
     * - GPS position feedback with velocity estimation
     * - Pilot override detection through stick deflection monitoring
     * - Smooth position target updates during pilot control
     * - Wind/current disturbance rejection through velocity feedback
     * - Configurable control gains and deadband settings
     * - Integration with vertical position control from base class
     * 
     * @note Called from run() method as part of integrated 3D control loop
     * 
     * Source: /ArduSub/mode.h:1135
     */
    void control_horizontal();
};


/**
 * @brief Circle mode - autonomous circular flight patterns
 * 
 * @details ModeCircle provides autonomous circular flight capability for
 *          underwater inspection, survey operations, and area monitoring.
 *          The mode maintains precise circular paths around configurable
 *          center points with automatic depth and speed control.
 * 
 * Key features:
 * - Configurable center point and radius for circular patterns
 * - Clockwise and counter-clockwise rotation options
 * - Automatic depth control during circular motion
 * - Configurable flight speed and angular velocity
 * - Smooth entry and exit from circular patterns
 * 
 * Circle control characteristics:
 * - GPS-based navigation for precise circular paths
 * - Automatic heading control tangent to circle
 * - Constant ground speed maintenance
 * - Integration with position control for smooth operation
 * - Configurable vertical behavior (constant depth or follow terrain)
 * 
 * Applications:
 * - Underwater structure inspection
 * - Archaeological site documentation
 * - Search pattern execution
 * - Environmental monitoring surveys
 * - Photogrammetry data collection
 * 
 * @note Circle parameters are typically configured via mission commands
 *       or ground control station interfaces
 * 
 * @warning Requires GPS and depth sensors for proper circular navigation
 *          and obstacle avoidance capabilities
 * 
 * Source: /ArduSub/mode.h:1223-1248
 */
class ModeCircle : public Mode
{

public:
    /**
     * @brief Inherit base class constructor
     * 
     * @details Uses base Mode constructor and initializes circle-specific
     *          control systems and navigation parameters.
     * 
     * Source: /ArduSub/mode.h:1228
     */
    using Mode::Mode;

    /**
     * @brief Execute circular flight control logic
     * 
     * @details Implements autonomous circular motion by calculating
     *          tangential velocity vectors and coordinating position
     *          control to maintain precise circular paths.
     * 
     * Circle control algorithm:
     * - Calculate current position relative to circle center
     * - Determine tangential velocity vector for circular motion
     * - Apply configured angular velocity and radius constraints
     * - Update position control targets for smooth circular motion
     * - Monitor circle completion and transition criteria
     * - Coordinate depth control with horizontal circular motion
     * 
     * @note Called at main loop rate for smooth circular flight
     * 
     * Source: /ArduSub/mode.h:1230
     */
    virtual void run() override;

    /**
     * @brief Initialize circular flight mode systems
     * 
     * @details Sets up circle mode with validation of sensor requirements
     *          and initialization of circular navigation parameters.
     *          Configures position control for circular motion.
     * 
     * Initialization tasks:
     * - Validate GPS and depth sensor availability
     * - Initialize position control system for circular navigation
     * - Set up circle parameters (center, radius, direction)
     * - Configure circular motion control gains and limits
     * - Initialize heading control for tangential flight
     * - Set initial position and entry trajectory
     * 
     * @param[in] ignore_checks Skip sensor validation if true (emergency use)
     * 
     * @return true If GPS, depth sensors healthy and circle navigation ready
     * @return false If required sensors unavailable or initialization failed
     * 
     * Source: /ArduSub/mode.h:1232
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - required for circular navigation
     * 
     * @return true Circle mode requires GPS for precise circular paths
     * 
     * Source: /ArduSub/mode.h:1233
     */
    bool requires_GPS() const override { return true; }
    
    /**
     * @brief Altitude sensor requirement check - required for depth control
     * 
     * @return true Circle mode requires depth sensors for altitude control
     * 
     * Source: /ArduSub/mode.h:1234
     */
    bool requires_altitude() const override { return true; }
    
    /**
     * @brief Arming permission check - allows arming for autonomous circles
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Circle mode permits arming for autonomous operation
     * 
     * Source: /ArduSub/mode.h:1235
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - circle mode is fully autonomous
     * 
     * @return true Circle mode provides autonomous circular flight control
     * 
     * Source: /ArduSub/mode.h:1236
     */
    bool is_autopilot() const override { return true; }

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "CIRCLE" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:1240
     */
    const char *name() const override { return "CIRCLE"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "CIRC" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:1241
     */
    const char *name4() const override { return "CIRC"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::CIRCLE Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:1242
     */
    Mode::Number number() const override { return Mode::Number::CIRCLE; }
};

/**
 * @brief Surface mode - emergency ascent with manual horizontal control
 * 
 * @details ModeSurface provides emergency surface capability with automatic
 *          ascent to the water surface while maintaining pilot control over
 *          horizontal movement. This mode is critical for emergency situations,
 *          maintenance operations, and planned surface operations.
 * 
 * Key characteristics:
 * - Automatic ascent to surface (zero depth)
 * - Pilot maintains full horizontal control authority
 * - Emergency ascent rate limiting for safety
 * - Operation independent of depth sensors when necessary
 * - Automatic surface detection and control mode switching
 * 
 * Surface ascent behavior:
 * - Gradual ascent at configured maximum rate
 * - Automatic deceleration as surface approaches
 * - Surface hold capability once surface is reached
 * - Emergency ascent override for critical situations
 * - Integration with safety systems for emergency scenarios
 * 
 * Control authority distribution:
 * - Vertical: Fully automatic ascent control
 * - Horizontal: Full pilot control (roll, pitch, yaw)
 * - Speed: Pilot controlled forward/lateral movement
 * - Depth: Automatic surface targeting with override capability
 * 
 * Safety features:
 * - Maximum ascent rate limiting prevents decompression issues
 * - Surface detection prevents overshooting water surface
 * - Emergency ascent capability bypasses normal rate limits
 * - Sensor failure fallback modes for critical situations
 * 
 * @note This mode can operate with degraded sensor conditions,
 *       making it suitable for emergency and recovery operations
 * 
 * @warning Surface operations require awareness of boat traffic,
 *          weather conditions, and surface hazards
 * 
 * Source: /ArduSub/mode.h:1325-1356
 */
class ModeSurface : public Mode
{

public:
    /**
     * @brief Inherit base class constructor
     * 
     * @details Uses base Mode constructor and initializes surface mode
     *          specific systems including ascent control and surface detection.
     * 
     * Source: /ArduSub/mode.h:1330
     */
    using Mode::Mode;

    /**
     * @brief Execute surface ascent control logic
     * 
     * @details Implements automatic ascent control while preserving pilot
     *          authority over horizontal movement. Coordinates between
     *          automatic vertical control and manual horizontal control.
     * 
     * Surface control algorithm:
     * - Monitor current depth and calculate ascent requirements
     * - Apply configured ascent rate limiting and safety margins
     * - Process pilot horizontal control inputs (roll, pitch, yaw)
     * - Maintain surface target depth with appropriate control authority
     * - Handle surface detection and maintain surface position
     * - Coordinate emergency ascent overrides when needed
     * 
     * @note Provides smooth integration of automatic and manual control
     * 
     * Source: /ArduSub/mode.h:1332
     */
    virtual void run() override;

    /**
     * @brief Initialize surface mode systems
     * 
     * @details Sets up surface mode operation with validation of available
     *          sensors and initialization of ascent control systems.
     *          Configures backup operation modes for sensor failures.
     * 
     * Initialization tasks:
     * - Check depth sensor availability (preferred but not required)
     * - Initialize ascent control system with safety parameters
     * - Configure surface detection algorithms and thresholds
     * - Set up pilot override detection for horizontal control
     * - Initialize emergency ascent capability and rate limits
     * - Configure nobaro_mode for operation without depth sensors
     * 
     * @param[in] ignore_checks Skip sensor validation if true (emergency use)
     * 
     * @return true Surface mode initialization successful
     * @return false Initialization failed (rare - mode has minimal requirements)
     * 
     * Source: /ArduSub/mode.h:1334
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - not required for surface operations
     * 
     * @return false Surface mode can operate without GPS dependency
     * 
     * Source: /ArduSub/mode.h:1335
     */
    bool requires_GPS() const override { return false; }
    
    /**
     * @brief Altitude sensor requirement check - preferred but not required
     * 
     * @return false Surface mode can operate without depth sensors (emergency capability)
     * 
     * Source: /ArduSub/mode.h:1336
     */
    bool requires_altitude() const override { return false; }
    
    /**
     * @brief Arming permission check - allows arming for surface operations
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Surface mode permits arming for emergency and planned operations
     * 
     * Source: /ArduSub/mode.h:1337
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - surface mode provides automatic ascent
     * 
     * @return true Surface mode provides autonomous vertical control
     * 
     * Source: /ArduSub/mode.h:1338
     */
    bool is_autopilot() const override { return true; }

protected:
    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "SURFACE" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:1341
     */
    const char *name() const override { return "SURFACE"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "SURF" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:1342
     */
    const char *name4() const override { return "SURF"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::SURFACE Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:1343
     */
    Mode::Number number() const override { return Mode::Number::SURFACE; }
    
    /**
     * @brief No-barometer operation mode flag
     * 
     * @details Flag indicating whether surface mode is operating without
     *          depth sensor feedback. When true, ascent control relies on
     *          time-based algorithms and pilot feedback rather than sensor data.
     * 
     * @note Set during initialization based on depth sensor availability
     * 
     * Source: /ArduSub/mode.h:1344
     */
    bool nobaro_mode;
};


/**
 * @brief Motor detection mode - automatic motor orientation detection
 * 
 * @details ModeMotordetect provides automated motor orientation detection
 *          for initial vehicle setup and configuration. This mode systematically
 *          tests each motor/thruster to determine proper orientation and
 *          connection, enabling automatic configuration of motor mixing parameters.
 * 
 * Key capabilities:
 * - Sequential motor testing and response measurement
 * - Automatic detection of motor orientation (forward, reverse)
 * - Motor connection validation and fault detection
 * - IMU-based movement detection for motor mapping
 * - Automatic motor mixing configuration based on detected layout
 * 
 * Detection process:
 * - Individually activate each motor at low power
 * - Monitor IMU response to determine thrust direction
 * - Map motor positions relative to vehicle center of mass
 * - Validate motor response consistency and health
 * - Generate optimized motor mixing parameters
 * - Save detected configuration to vehicle parameters
 * 
 * Setup automation features:
 * - Automatic frame type detection based on motor configuration
 * - Motor direction assignment (clockwise/counter-clockwise)
 * - Thrust scaling factor calculation for balanced control
 * - Detection of failed or disconnected motors
 * - Integration with vehicle setup wizard systems
 * 
 * Safety features:
 * - Low power testing prevents vehicle damage
 * - Automatic abort on excessive vehicle movement
 * - Motor health monitoring during detection sequence
 * - Safe defaults on detection failure
 * 
 * @note This mode is typically used during initial vehicle setup
 *       and after hardware modifications or motor replacement
 * 
 * @warning Should only be used in controlled environments with
 *          vehicle secured to prevent uncontrolled movement
 * 
 * Source: /ArduSub/mode.h:1480-1513
 */
class ModeMotordetect : public Mode
{

public:
    /**
     * @brief Inherit base class constructor
     * 
     * @details Uses base Mode constructor and initializes motor detection
     *          systems including test sequencing and response measurement.
     * 
     * Source: /ArduSub/mode.h:1485
     */
    using Mode::Mode;

    /**
     * @brief Execute motor detection test sequence
     * 
     * @details Implements systematic motor testing algorithm including
     *          individual motor activation, response measurement, and
     *          configuration parameter generation based on detected layout.
     * 
     * Detection algorithm:
     * - Initialize test sequence and safety monitoring
     * - Activate each motor individually at calibrated test power
     * - Monitor IMU accelerometer and gyroscope response
     * - Calculate thrust vectors and moments from measured responses
     * - Determine motor positions and orientations
     * - Generate motor mixing matrix based on detected geometry
     * - Validate configuration and save parameters
     * 
     * @note Detection sequence may take several minutes to complete
     *       all motors and validate results
     * 
     * Source: /ArduSub/mode.h:1487
     */
    virtual void run() override;

    /**
     * @brief Initialize motor detection mode systems
     * 
     * @details Sets up motor detection with validation of sensor requirements
     *          and initialization of test parameters and safety systems.
     * 
     * Initialization tasks:
     * - Validate IMU health and calibration for response measurement
     * - Initialize motor test sequence and power levels
     * - Set up safety monitoring and abort conditions
     * - Configure data collection systems for response analysis
     * - Initialize motor mixing parameter generation algorithms
     * - Prepare parameter storage systems for configuration updates
     * 
     * @param[in] ignore_checks Skip sensor validation if true (not recommended)
     * 
     * @return true If IMU healthy and detection systems ready
     * @return false If IMU unavailable or initialization failed
     * 
     * @warning Detection requires healthy IMU for accurate results
     * 
     * Source: /ArduSub/mode.h:1489
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief GPS requirement check - not required for motor detection
     * 
     * @return false Motor detection operates using only IMU sensors
     * 
     * Source: /ArduSub/mode.h:1490
     */
    bool requires_GPS() const override { return false; }
    
    /**
     * @brief Altitude sensor requirement check - not required for detection
     * 
     * @return false Motor detection uses IMU motion sensing, not depth
     * 
     * Source: /ArduSub/mode.h:1491
     */
    bool requires_altitude() const override { return false; }
    
    /**
     * @brief Arming permission check - allows arming for motor testing
     * 
     * @param[in] from_gcs Source of arming request (unused)
     * 
     * @return true Motor detection requires arming to activate motors
     * 
     * Source: /ArduSub/mode.h:1492
     */
    bool allows_arming(bool from_gcs) const override { return true; }
    
    /**
     * @brief Autopilot mode check - motor detection is automated
     * 
     * @return true Motor detection provides autonomous test sequence
     * 
     * Source: /ArduSub/mode.h:1493
     */
    bool is_autopilot() const override { return true; }

protected:

    /**
     * @brief Get mode name for display and telemetry
     * 
     * @return "MOTORDETECT" Full mode name for user interfaces
     * 
     * Source: /ArduSub/mode.h:1497
     */
    const char *name() const override { return "MOTORDETECT"; }
    
    /**
     * @brief Get abbreviated mode name for compact displays
     * 
     * @return "DETE" Four-character abbreviation for OSD and telemetry
     * 
     * Source: /ArduSub/mode.h:1498
     */
    const char *name4() const override { return "DETE"; }
    
    /**
     * @brief Get unique mode number identifier
     * 
     * @return Mode::Number::MOTOR_DETECT Standardized mode number for MAVLink
     * 
     * Source: /ArduSub/mode.h:1499
     */
    Mode::Number number() const override { return Mode::Number::MOTOR_DETECT; }
};
