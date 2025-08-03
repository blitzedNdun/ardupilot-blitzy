# ArduPlane Flight Modes API Reference

## Overview

ArduPlane implements a comprehensive flight mode system providing autonomous and manual control capabilities for fixed-wing aircraft and VTOL (Vertical Take-Off and Landing) vehicles. The flight mode architecture follows an object-oriented design with a common base class (`Mode`) and specialized implementations for each flight mode.

**Key Features:**
- **26+ flight modes** supporting diverse aircraft configurations and mission requirements
- **Real-time mode transitions** with safety validation and failsafe integration
- **VTOL hybrid aircraft support** through QuadPlane integration
- **Mission execution capabilities** with autonomous navigation and landing
- **Safety-critical validation** through pre-arm checks and failsafe mechanisms

## Mode Base Class Architecture

### Mode Class Interface

```cpp
/**
 * @brief Base class for all ArduPlane flight modes
 * 
 * @details The Mode class defines the common interface for all flight modes in ArduPlane.
 *          Each flight mode inherits from this base class and implements mode-specific 
 *          behavior through virtual method overrides. The base class handles common
 *          functionality including mode entry/exit, safety validation, and hardware
 *          abstraction layer integration.
 * 
 * @note All flight modes must implement the pure virtual methods: mode_number(), 
 *       name(), name4(), and update()
 * 
 * @warning Mode transitions must be validated through the vehicle's mode change 
 *          system to ensure safe operation and proper state management
 */
class Mode
{
public:
    /**
     * @brief Flight mode enumeration defining all available modes
     * 
     * @details Each mode has a unique numerical identifier used for MAVLink
     *          communication, parameter storage, and internal mode management.
     *          The enumeration includes traditional fixed-wing modes and
     *          QuadPlane VTOL modes for hybrid aircraft configurations.
     */
    enum Number : uint8_t {
        MANUAL        = 0,   ///< Direct pilot control, no stabilization
        CIRCLE        = 1,   ///< Autonomous circular flight pattern
        STABILIZE     = 2,   ///< Attitude stabilization with manual throttle
        TRAINING      = 3,   ///< Limited stabilization for pilot training
        ACRO          = 4,   ///< Aerobatic mode with rate control
        FLY_BY_WIRE_A = 5,   ///< Stabilized mode with airspeed control
        FLY_BY_WIRE_B = 6,   ///< Stabilized mode with altitude hold
        CRUISE        = 7,   ///< Heading and altitude hold with throttle control
        AUTOTUNE      = 8,   ///< Automatic PID parameter tuning
        AUTO          = 10,  ///< Autonomous mission execution
        RTL           = 11,  ///< Return to launch with automatic landing
        LOITER        = 12,  ///< Hold position in circular pattern
        TAKEOFF       = 13,  ///< Autonomous takeoff sequence
        AVOID_ADSB    = 14,  ///< Automatic collision avoidance
        GUIDED        = 15,  ///< Ground control station guided flight
        INITIALISING  = 16,  ///< System initialization state
        // VTOL QuadPlane modes (HAL_QUADPLANE_ENABLED)
        QSTABILIZE    = 17,  ///< VTOL attitude stabilization
        QHOVER        = 18,  ///< VTOL position hold
        QLOITER       = 19,  ///< VTOL loiter with position control
        QLAND         = 20,  ///< VTOL autonomous landing
        QRTL          = 21,  ///< VTOL return to launch
        QAUTOTUNE     = 22,  ///< VTOL automatic tuning
        QACRO         = 23,  ///< VTOL aerobatic mode
        THERMAL       = 24,  ///< Thermal soaring mode
        LOITER_ALT_QLAND = 25, ///< Loiter then VTOL land
        AUTOLAND      = 26,  ///< Autonomous landing approach
    };

    /**
     * @brief Enter the flight mode with safety validation
     * 
     * @details Performs mode entry procedures including state initialization,
     *          safety system configuration, and mode-specific setup. This method
     *          coordinates with the vehicle's systems to ensure safe mode transitions.
     * 
     * @return true if mode entry successful, false if mode change denied
     * 
     * @note This method handles common setup procedures before calling the
     *       mode-specific _enter() method for custom initialization
     * 
     * @warning Failure to enter a mode may indicate safety violations or
     *          system configuration issues requiring immediate attention
     */
    bool enter();

    /**
     * @brief Exit the flight mode with cleanup procedures
     * 
     * @details Performs mode exit procedures including state cleanup,
     *          controller reset, and mode-specific shutdown operations.
     *          Called automatically during mode transitions.
     * 
     * @note Calls the mode-specific _exit() method for custom cleanup
     */
    void exit();

    /**
     * @brief Execute mode-specific control logic (main control loop)
     * 
     * @details Called at the main loop rate (typically 400Hz) to execute
     *          mode-specific control algorithms. Default implementation
     *          calls update() followed by standard controller operations.
     * 
     * @note Override this method for modes requiring custom control timing
     *       or specialized controller integration
     */
    virtual void run();

    /**
     * @brief Get the unique numerical identifier for this mode
     * 
     * @return Mode::Number enumeration value
     * 
     * @note Pure virtual method - must be implemented by all mode subclasses
     */
    virtual Number mode_number() const = 0;

    /**
     * @brief Get the full text name of the flight mode
     * 
     * @return Null-terminated string containing the mode name
     * 
     * @note Pure virtual method - must be implemented by all mode subclasses
     */
    virtual const char *name() const = 0;

    /**
     * @brief Get the 4-character abbreviated mode name
     * 
     * @return Exactly 4-character string for display purposes
     * 
     * @note Pure virtual method - must be implemented by all mode subclasses
     *       Used for telemetry displays and compact status reporting
     */
    virtual const char *name4() const = 0;

    /**
     * @brief Validate pre-arm safety checks for this mode
     * 
     * @param[in] buflen Size of the error message buffer
     * @param[out] buffer Buffer to store error messages if checks fail
     * 
     * @return true if all pre-arm checks pass, false if safety violations detected
     * 
     * @note This method aggregates both common and mode-specific safety checks
     *       to ensure safe vehicle operation before arming
     * 
     * @warning Vehicle will not arm if pre-arm checks fail - resolve all
     *          reported issues before attempting flight operations
     */
    bool pre_arm_checks(size_t buflen, char *buffer) const;

protected:
    /**
     * @brief Mode-specific entry validation and initialization
     * 
     * @details Override this method to implement custom mode entry logic
     *          including parameter validation, system state checks, and
     *          mode-specific initialization procedures.
     * 
     * @return true if mode entry successful, false to deny mode change
     * 
     * @note Called by the public enter() method after common initialization
     */
    virtual bool _enter() { return true; }

    /**
     * @brief Mode-specific cleanup and exit procedures
     * 
     * @details Override this method to implement custom cleanup logic
     *          when exiting the mode, including state reset and resource
     *          deallocation.
     * 
     * @note Called by the public exit() method before common cleanup
     */
    virtual void _exit() { return; }

    /**
     * @brief Mode-specific pre-arm safety validation
     * 
     * @param[in] buflen Size of the error message buffer
     * @param[out] buffer Buffer to store mode-specific error messages
     * 
     * @return true if mode-specific checks pass, false otherwise
     * 
     * @note Override this method to implement additional safety checks
     *       specific to the flight mode's operational requirements
     */
    virtual bool _pre_arm_checks(size_t buflen, char *buffer) const;

public:
    // Mode Capability Queries

    /**
     * @brief Check if this is a VTOL flight mode
     * 
     * @return true for QuadPlane VTOL modes, false for fixed-wing modes
     * 
     * @note VTOL modes require different control algorithms and system
     *       configurations compared to traditional fixed-wing flight
     */
    virtual bool is_vtol_mode() const { return false; }

    /**
     * @brief Check if mode uses manual throttle control in VTOL operations
     * 
     * @return true if pilot controls vertical throttle directly
     * 
     * @note Affects throttle input processing and failsafe behavior
     *       in QuadPlane configurations
     */
    virtual bool is_vtol_man_throttle() const;

    /**
     * @brief Check if this is a manual VTOL flight mode
     * 
     * @return true for VTOL modes with direct pilot control
     * 
     * @note Manual VTOL modes provide direct pilot control over
     *       multirotor-style flight operations
     */
    virtual bool is_vtol_man_mode() const { return false; }

    /**
     * @brief Check if mode supports guided operation
     * 
     * @return true for modes accepting real-time guidance commands
     * 
     * @note Guided modes accept navigation commands from ground control
     *       stations or companion computers during flight
     */
    virtual bool is_guided_mode() const { return false; }

    /**
     * @brief Check if mode allows terrain following disable via switch
     * 
     * @return true if terrain following can be disabled by pilot
     * 
     * @note Provides pilot override capability for terrain-following
     *       navigation in challenging terrain conditions
     */
    virtual bool allows_terrain_disable() const { return false; }

    /**
     * @brief Check if mode supports automatic thermal soaring
     * 
     * @return true if mode can automatically switch to thermal mode
     * 
     * @note Used by the soaring system to determine when automatic
     *       thermal detection and mode switching is appropriate
     */
    virtual bool does_automatic_thermal_switch() const { return false; }

    /**
     * @brief Check if mode allows throttle nudging by pilot
     * 
     * @return true if pilot throttle input modifies auto-throttle
     * 
     * @note Throttle nudging allows pilot override of automatic
     *       throttle control based on airspeed nudge parameters
     */
    virtual bool allows_throttle_nudging() const { return false; }

    /**
     * @brief Check if mode performs autonomous navigation
     * 
     * @return true if mode controls aircraft navigation automatically
     * 
     * @note Affects stick mixing behavior and pilot input processing
     *       when STICK_MIXING parameter is set to 0
     */
    virtual bool does_auto_navigation() const { return false; }

    /**
     * @brief Check if mode performs automatic throttle control
     * 
     * @return true if mode uses automatic throttle management
     * 
     * @note Auto-throttle modes use TECS (Total Energy Control System)
     *       for airspeed and altitude control
     */
    virtual bool does_auto_throttle() const { return false; }

    /**
     * @brief Check if mode supports autotuning via switch
     * 
     * @return true if autotuning can be activated in this mode
     * 
     * @note Autotuning optimizes PID controller parameters through
     *       automated flight maneuvers and response analysis
     */
    virtual bool mode_allows_autotuning() const { return false; }

    /**
     * @brief Check if aircraft is currently landing
     * 
     * @return true if mode is executing landing procedures
     * 
     * @note Used by various systems to modify behavior during
     *       landing approach and touchdown phases
     */
    virtual bool is_landing() const { return false; }

    /**
     * @brief Check if aircraft is currently taking off
     * 
     * @return true if mode is executing takeoff procedures
     * 
     * @note Affects ground handling, control authority limits,
     *       and system behavior during takeoff sequence
     */
    virtual bool is_taking_off() const;

    // Core Mode Interface Methods

    /**
     * @brief Execute mode-specific control updates
     * 
     * @details Pure virtual method called at the main loop rate to execute
     *          mode-specific control logic. Implementations must calculate
     *          control outputs and update vehicle state as appropriate.
     * 
     * @note This is the primary control method that defines each mode's
     *       unique behavior and control algorithms
     * 
     * @warning Must be implemented by all mode subclasses - failure to
     *          implement will result in compilation errors
     */
    virtual void update() = 0;

    /**
     * @brief Execute navigation-specific updates for autonomous modes
     * 
     * @details Called for modes that perform autonomous navigation to
     *          update waypoint following, path planning, and navigation
     *          state management.
     * 
     * @note Default implementation does nothing - override for modes
     *       requiring navigation capabilities
     */
    virtual void navigate() { return; }

    /**
     * @brief Update target altitude for altitude-controlling modes
     * 
     * @details Called to update altitude targets based on mission
     *          requirements, terrain following, or mode-specific logic.
     *          Default implementation handles landing approach calculations.
     * 
     * @note Override for modes with specialized altitude control logic
     */
    virtual void update_target_altitude();

    /**
     * @brief Handle guided target request from ground control station
     * 
     * @param[in] target_loc Location target from GCS command
     * 
     * @return true if target accepted and processed, false if rejected
     * 
     * @note Default implementation rejects all guided requests - override
     *       for modes supporting real-time guidance commands
     */
    virtual bool handle_guided_request(Location target_loc) { return false; }

protected:
    // Hardware Abstraction Layer References
#if HAL_QUADPLANE_ENABLED
    AC_PosControl*& pos_control;              ///< VTOL position control reference
    AC_AttitudeControl_Multi*& attitude_control; ///< VTOL attitude control reference  
    AC_Loiter*& loiter_nav;                   ///< VTOL loiter navigation reference
    QuadPlane& quadplane;                     ///< QuadPlane system reference
    QuadPlane::PosControlState &poscontrol;   ///< Position control state reference
#endif
    AP_AHRS& ahrs;                           ///< Attitude and heading reference system
};
```

## Flight Mode State Machine

The ArduPlane flight mode system implements a comprehensive state machine managing transitions between different operational modes with safety validation and failsafe integration.

```mermaid
stateDiagram-v2
    [*] --> INITIALISING : System Boot
    
    INITIALISING --> MANUAL : Manual Control
    INITIALISING --> STABILIZE : Stabilized Flight
    
    MANUAL --> STABILIZE : Stability Assistance
    MANUAL --> ACRO : Aerobatic Flight
    MANUAL --> TRAINING : Learning Mode
    
    STABILIZE --> FLY_BY_WIRE_A : Airspeed Control
    STABILIZE --> FLY_BY_WIRE_B : Altitude Hold
    STABILIZE --> MANUAL : Direct Control
    
    FLY_BY_WIRE_A --> FLY_BY_WIRE_B : Add Altitude Hold
    FLY_BY_WIRE_A --> CRUISE : Navigation Control
    FLY_BY_WIRE_A --> AUTOTUNE : Parameter Tuning
    
    FLY_BY_WIRE_B --> CRUISE : Heading Control
    FLY_BY_WIRE_B --> LOITER : Position Hold
    FLY_BY_WIRE_B --> AUTO : Mission Execution
    
    CRUISE --> LOITER : Position Hold
    CRUISE --> AUTO : Mission Mode
    CRUISE --> RTL : Return Home
    
    LOITER --> AUTO : Mission Start
    LOITER --> RTL : Return Home
    LOITER --> CIRCLE : Circular Pattern
    
    AUTO --> RTL : Mission Complete
    AUTO --> LOITER : Mission Pause
    AUTO --> GUIDED : GCS Control
    AUTO --> QLAND : VTOL Landing
    
    RTL --> LOITER : Mission Resume
    RTL --> AUTO : Mission Restart  
    RTL --> QRTL : VTOL Return
    
    GUIDED --> AUTO : Mission Resume
    GUIDED --> LOITER : Position Hold
    GUIDED --> RTL : Return Home
    
    TAKEOFF --> AUTO : Mission Continue
    TAKEOFF --> LOITER : Hold Position
    TAKEOFF --> RTL : Emergency Return
    
    state "VTOL Modes" as vtol {
        QSTABILIZE --> QHOVER : Position Control
        QHOVER --> QLOITER : Advanced Hold
        QLOITER --> QLAND : Landing
        QLOITER --> QRTL : Return Home
        QACRO --> QSTABILIZE : Stabilization
        QAUTOTUNE --> QHOVER : Tuning Complete
    }
    
    note right of vtol
        VTOL modes available when
        HAL_QUADPLANE_ENABLED
        and QuadPlane configured
    end note
    
    state "Failsafe Transitions" as failsafe {
        Any_Mode --> RTL : RC Lost
        Any_Mode --> QLAND : Battery Critical (VTOL)
        Any_Mode --> GUIDED : GCS Failsafe
        Any_Mode --> CIRCLE : GPS Lost
    }
    
    note right of failsafe
        Failsafe transitions override
        normal mode selection based
        on system health and safety
    end note
```

## Individual Flight Mode API Documentation

### Manual Mode (MANUAL)

```cpp
/**
 * @brief Direct pilot control with no stabilization assistance
 * 
 * @details Manual mode provides direct pilot control over all aircraft surfaces
 *          without any computer assistance. Control inputs are passed directly
 *          to servos with minimal processing, providing maximum pilot authority
 *          but requiring advanced piloting skills.
 * 
 * @warning Manual mode provides no stability assistance - suitable only for
 *          experienced pilots with properly configured aircraft
 * 
 * @note Control Authority:
 *       - Roll: Direct aileron control
 *       - Pitch: Direct elevator control  
 *       - Yaw: Direct rudder control
 *       - Throttle: Direct motor/ESC control
 */
class ModeManual : public Mode
{
public:
    Number mode_number() const override { return Number::MANUAL; }
    const char *name() const override { return "MANUAL"; }
    const char *name4() const override { return "MANU"; }

    /**
     * @brief Execute manual control update
     * 
     * @details Reads pilot control inputs and applies exponential curves
     *          before sending commands directly to servo outputs. No
     *          stability augmentation or envelope protection is provided.
     */
    void update() override;

    /**
     * @brief Execute manual mode control loop
     * 
     * @details Resets all automatic controllers to prevent interference
     *          with direct pilot control inputs.
     */
    void run() override;

    /**
     * @brief Check if throttle limits should be applied
     * 
     * @return true only for QuadPlane with idle governor option enabled
     * 
     * @note Manual mode typically bypasses throttle limits for maximum
     *       pilot authority, except in specific QuadPlane configurations
     */
    bool use_throttle_limits() const override;

    /**
     * @brief Check if battery voltage compensation should be applied
     * 
     * @return false - manual mode uses raw throttle commands
     * 
     * @note Battery compensation would interfere with direct pilot
     *       control authority in manual flight
     */
    bool use_battery_compensation() const override { return false; }
};
```

### Stabilize Mode (STABILIZE)

```cpp
/**
 * @brief Attitude stabilization with manual throttle control
 * 
 * @details Stabilize mode provides attitude stabilization while maintaining
 *          manual throttle control. The autopilot maintains level flight
 *          when pilot inputs are neutral and provides coordinated turns
 *          based on pilot roll commands.
 * 
 * @note Control Authority:
 *       - Roll: Stabilized roll angle control with pilot input
 *       - Pitch: Stabilized pitch angle control with pilot input
 *       - Yaw: Coordinated turn assistance
 *       - Throttle: Direct pilot control
 * 
 * @warning Pilot must maintain appropriate airspeed through throttle control
 */
class ModeStabilize : public Mode
{
public:
    Number mode_number() const override { return Number::STABILIZE; }
    const char *name() const override { return "STABILIZE"; }
    const char *name4() const override { return "STAB"; }

    /**
     * @brief Execute stabilized control update
     * 
     * @details Combines pilot inputs with attitude stabilization to maintain
     *          controlled flight. Uses rate controllers to achieve desired
     *          attitude angles while allowing pilot override.
     */
    void update() override;

    /**
     * @brief Execute stabilize mode control loop
     * 
     * @details Runs attitude controllers and applies stick mixing for
     *          smooth pilot input integration with stabilization systems.
     */
    void run() override;

private:
    /**
     * @brief Apply direct stick mixing for control surface commands
     * 
     * @details Combines pilot stick inputs directly with stabilization
     *          commands to provide immediate response while maintaining
     *          stability assistance.
     */
    void stabilize_stick_mixing_direct();
};
```

### Fly-By-Wire A Mode (FLY_BY_WIRE_A)

```cpp
/**
 * @brief Stabilized flight with airspeed control
 * 
 * @details FBW-A mode provides attitude stabilization with automatic airspeed
 *          control. Pilot controls desired bank angle and pitch attitude while
 *          the autopilot maintains target airspeed through throttle management.
 * 
 * @note Control Authority:
 *       - Roll: Bank angle control (±45° typical limit)
 *       - Pitch: Pitch attitude control with envelope protection
 *       - Yaw: Coordinated turn assistance  
 *       - Throttle: Automatic airspeed control via TECS
 * 
 * @warning Requires proper airspeed sensor calibration for safe operation
 */
class ModeFBWA : public Mode
{
public:
    Number mode_number() const override { return Number::FLY_BY_WIRE_A; }
    const char *name() const override { return "FLY_BY_WIRE_A"; }
    const char *name4() const override { return "FBWA"; }

    /**
     * @brief Execute FBW-A control update
     * 
     * @details Processes pilot inputs to generate attitude targets while
     *          managing airspeed control through TECS integration. Provides
     *          envelope protection and coordinated flight characteristics.
     */
    void update() override;

    /**
     * @brief Execute FBW-A control loop with autotuning support
     * 
     * @details Runs stabilization controllers with support for automatic
     *          parameter tuning when enabled via switch or command.
     */
    void run() override;

    /**
     * @brief Check if mode supports autotuning
     * 
     * @return true - FBW-A supports automatic PID parameter optimization
     * 
     * @note Autotuning in FBW-A optimizes attitude control parameters
     *       through automated flight maneuvers and response analysis
     */
    bool mode_allows_autotuning() const override { return true; }
};
```

### Auto Mode (AUTO)

```cpp
/**
 * @brief Autonomous mission execution with waypoint navigation
 * 
 * @details Auto mode executes pre-programmed missions consisting of waypoints,
 *          commands, and autonomous behaviors. Provides complete autonomous
 *          flight capability including takeoff, navigation, and landing.
 * 
 * @note Mission Capabilities:
 *       - Waypoint navigation with altitude and airspeed control
 *       - Conditional commands and logic branching  
 *       - Camera and payload control integration
 *       - Automatic takeoff and landing sequences
 *       - Formation flying and coordination support
 * 
 * @warning Requires valid mission uploaded and GPS lock for safe operation
 */
class ModeAuto : public Mode
{
public:
    Number mode_number() const override { return Number::AUTO; }
    const char *name() const override { return "AUTO"; }
    const char *name4() const override { return "AUTO"; }

    /**
     * @brief Execute autonomous mission control
     * 
     * @details Processes current mission command and executes appropriate
     *          navigation, control, or payload actions. Handles mission
     *          sequencing and error recovery automatically.
     */
    void update() override;

    /**
     * @brief Execute autonomous navigation updates
     * 
     * @details Updates waypoint following, path planning, and mission
     *          advancement logic. Coordinates with TECS for airspeed
     *          and altitude management during navigation.
     */
    void navigate() override;

    /**
     * @brief Check if mode supports automatic thermal switching
     * 
     * @return true - Auto mode can automatically engage thermal soaring
     * 
     * @note Thermal switching allows automatic detection and exploitation
     *       of rising air masses for energy-efficient flight
     */
    bool does_automatic_thermal_switch() const override { return true; }

    /**
     * @brief Check if throttle nudging is allowed
     * 
     * @return true - pilot can influence auto-throttle via stick input
     * 
     * @note Throttle nudging provides pilot override capability during
     *       autonomous flight for energy management or emergency response
     */
    bool allows_throttle_nudging() const override { return true; }

    /**
     * @brief Check if mode performs autonomous navigation
     * 
     * @return true when executing navigation commands, false during holds
     * 
     * @note Navigation state depends on current mission command type
     *       and execution phase
     */
    bool does_auto_navigation() const override;

    /**
     * @brief Check if mode uses automatic throttle control
     * 
     * @return true when TECS manages airspeed/altitude, false in manual phases
     * 
     * @note Auto-throttle state varies based on mission command requirements
     *       and aircraft configuration
     */
    bool does_auto_throttle() const override;

    /**
     * @brief Check if mode supports autotuning
     * 
     * @return true - Auto mode supports parameter optimization during flight
     * 
     * @note Autotuning can be activated via mission commands or pilot switch
     *       during appropriate flight phases
     */
    bool mode_allows_autotuning() const override { return true; }

    /**
     * @brief Check if aircraft is currently landing
     * 
     * @return true when executing landing approach or touchdown sequence
     * 
     * @note Landing detection affects various systems including gear
     *       deployment, flare control, and ground handling behavior
     */
    bool is_landing() const override;

    /**
     * @brief Process navigation delay command
     * 
     * @param[in] cmd Mission command containing delay parameters
     * 
     * @details Implements NAV_DELAY mission command for timed holds
     *          during autonomous flight operations
     */
    void do_nav_delay(const AP_Mission::Mission_Command& cmd);

    /**
     * @brief Verify navigation delay completion
     * 
     * @param[in] cmd Mission command being verified
     * 
     * @return true when delay period has elapsed
     */
    bool verify_nav_delay(const AP_Mission::Mission_Command& cmd);

    /**
     * @brief Verify altitude wait command completion
     * 
     * @param[in] cmd Mission command with altitude wait parameters
     * 
     * @return true when target altitude reached and maintained
     * 
     * @note Altitude wait commands include servo wiggle capability
     *       for ground observer confirmation of aircraft readiness
     */
    bool verify_altitude_wait(const AP_Mission::Mission_Command& cmd);

protected:
    /**
     * @brief Auto mode entry validation and initialization
     * 
     * @return true if mission is valid and systems ready
     * 
     * @details Validates mission integrity, initializes navigation state,
     *          and configures systems for autonomous operation. Handles
     *          QuadPlane-specific entry requirements and takeoff validation.
     * 
     * @warning Returns false if no valid mission exists or takeoff
     *          command missing when required for VTOL operations
     */
    bool _enter() override;

    /**
     * @brief Auto mode exit cleanup
     * 
     * @details Stops mission execution, handles landing sequence state,
     *          and performs cleanup for mode transition. Coordinates
     *          with landing system for proper sequence management.
     */
    void _exit() override;

    /**
     * @brief Auto mode pre-arm safety checks
     * 
     * @param[in] buflen Error message buffer size
     * @param[out] buffer Buffer for error messages
     * 
     * @return true if mission and systems ready for autonomous flight
     * 
     * @note Validates mission integrity, waypoint data, and system
     *       configuration before allowing armed autonomous operation
     */
    bool _pre_arm_checks(size_t buflen, char *buffer) const override;

private:
    // Navigation delay state management
    struct {
        uint32_t time_max_ms;      ///< Maximum delay duration in milliseconds
        uint32_t time_start_ms;    ///< Delay start timestamp
    } nav_delay;

    // Servo wiggle state for altitude wait commands
    struct {
        uint8_t stage;             ///< Current wiggle stage (0-3)
        uint32_t last_ms;          ///< Last wiggle timestamp
    } wiggle;

    /**
     * @brief Execute servo wiggle for ground observer signaling
     * 
     * @details Moves control surfaces in recognizable pattern to signal
     *          aircraft status during altitude wait commands
     */
    void wiggle_servos();
};
```

### Return to Launch Mode (RTL)

```cpp
/**
 * @brief Autonomous return to launch with automatic landing
 * 
 * @details RTL mode provides autonomous navigation back to the launch location
 *          followed by automatic landing. Includes climb-before-turn logic,
 *          loiter capabilities, and integration with QuadPlane VTOL systems.
 * 
 * @note RTL Sequence:
 *       1. Climb to RTL altitude (if below threshold)
 *       2. Navigate direct to home location
 *       3. Loiter at home (if RTL_RADIUS > 0)
 *       4. Automatic landing approach and touchdown
 * 
 * @warning Requires valid home location and sufficient battery for return flight
 */
class ModeRTL : public Mode  
{
public:
    Number mode_number() const override { return Number::RTL; }
    const char *name() const override { return "RTL"; }
    const char *name4() const override { return "RTL "; }

    /**
     * @brief Execute RTL navigation and control
     * 
     * @details Manages RTL flight phases including initial climb, navigation
     *          to home, and descent preparation. Implements climb-before-turn
     *          logic and bank angle limiting during initial climb phase.
     */
    void update() override;

    /**
     * @brief Execute RTL navigation logic
     * 
     * @details Handles waypoint navigation to home location, loiter patterns,
     *          and coordination with QuadPlane systems for VTOL approach
     *          and landing procedures.
     */
    void navigate() override;

    /**
     * @brief Check if throttle nudging is allowed
     * 
     * @return true - pilot can influence RTL throttle management
     * 
     * @note Throttle nudging allows pilot energy management during
     *       return flight for range optimization or obstacle avoidance
     */
    bool allows_throttle_nudging() const override { return true; }

    /**
     * @brief Check if mode performs autonomous navigation
     * 
     * @return true - RTL provides fully autonomous navigation to home
     */
    bool does_auto_navigation() const override { return true; }

    /**
     * @brief Check if mode uses automatic throttle control
     * 
     * @return true - RTL uses TECS for airspeed and altitude management
     */
    bool does_auto_throttle() const override { return true; }

protected:
    /**
     * @brief RTL mode entry and initialization
     * 
     * @return true - RTL entry always succeeds
     * 
     * @details Calculates RTL altitude, initializes navigation state,
     *          and coordinates with QuadPlane systems for VTOL-specific
     *          RTL behavior including QRTL mode switching logic.
     */
    bool _enter() override;

    /**
     * @brief RTL pre-arm checks (disabled)
     * 
     * @return false - RTL cannot be armed directly
     * 
     * @note RTL is intended as a failsafe/emergency mode and should
     *       not be used for normal takeoff operations
     */
    bool _pre_arm_checks(size_t buflen, char *buffer) const override { return false; }

private:
    /**
     * @brief Evaluate QRTL mode switching for QuadPlane aircraft
     * 
     * @return true if switched to QRTL mode
     * 
     * @details Evaluates conditions for switching from fixed-wing RTL
     *          to VTOL RTL based on distance to home, altitude, and
     *          QuadPlane configuration parameters.
     */
    bool switch_QRTL();
};
```

### Guided Mode (GUIDED)

```cpp
/**
 * @brief Ground control station guided flight operations
 * 
 * @details Guided mode accepts real-time navigation commands from ground
 *          control stations or companion computers. Provides autonomous
 *          flight capabilities with external guidance and mission flexibility.
 * 
 * @note Guided Capabilities:
 *       - Real-time waypoint updates via MAVLink
 *       - Loiter pattern control with configurable radius
 *       - Altitude and airspeed command processing
 *       - Integration with external path planning systems
 * 
 * @warning Requires continuous communication link for safe operation
 */
class ModeGuided : public Mode
{
public:
    Number mode_number() const override { return Number::GUIDED; }
    const char *name() const override { return "GUIDED"; }
    const char *name4() const override { return "GUID"; }

    /**
     * @brief Execute guided flight control
     * 
     * @details Processes guidance commands and executes navigation to
     *          commanded targets. Manages loiter patterns, altitude
     *          changes, and airspeed control based on GCS commands.
     */
    void update() override;

    /**
     * @brief Execute guided navigation updates
     * 
     * @details Updates navigation state based on current guidance target,
     *          manages waypoint following, and coordinates with TECS
     *          for altitude and airspeed management.
     */
    void navigate() override;

    /**
     * @brief Check if mode is guided
     * 
     * @return true - this is a guided flight mode
     */
    virtual bool is_guided_mode() const override { return true; }

    /**
     * @brief Check if throttle nudging is allowed
     * 
     * @return true - pilot can influence guided throttle control
     */
    bool allows_throttle_nudging() const override { return true; }

    /**
     * @brief Check if mode performs autonomous navigation
     * 
     * @return true - guided mode provides autonomous navigation to targets
     */
    bool does_auto_navigation() const override { return true; }

    /**
     * @brief Check if mode uses automatic throttle control
     * 
     * @return true - guided mode uses TECS for airspeed management
     */
    bool does_auto_throttle() const override { return true; }

    /**
     * @brief Handle guided target request from GCS
     * 
     * @param[in] target_loc Location target from guidance command
     * 
     * @return true if target accepted and navigation updated
     * 
     * @details Processes MAVLink guided target commands and updates
     *          navigation state for autonomous flight to new target
     */
    bool handle_guided_request(Location target_loc) override;

    /**
     * @brief Set loiter radius and direction for guided flight
     * 
     * @param[in] radius Loiter radius in meters (positive value)
     * @param[in] direction_is_ccw true for counter-clockwise, false for clockwise
     * 
     * @details Configures loiter pattern parameters for guided loiter
     *          operations around target locations
     */
    void set_radius_and_direction(const float radius, const bool direction_is_ccw);

    /**
     * @brief Update target altitude for guided operations
     * 
     * @details Processes altitude change commands and coordinates with
     *          TECS for smooth altitude transitions during guided flight
     */
    void update_target_altitude() override;

protected:
    /**
     * @brief Guided mode entry and initialization
     * 
     * @return true - guided mode entry always succeeds
     * 
     * @details Initializes guidance state and prepares systems for
     *          external command processing and autonomous navigation
     */
    bool _enter() override;

    /**
     * @brief Guided mode pre-arm checks (bypassed)
     * 
     * @return true - guided mode allows arming
     * 
     * @note Guided mode is suitable for takeoff operations when
     *       proper guidance commands are provided
     */
    bool _pre_arm_checks(size_t buflen, char *buffer) const override { return true; }

private:
    float active_radius_m;  ///< Current loiter radius in meters
};
```

## VTOL QuadPlane Flight Modes

ArduPlane supports hybrid VTOL aircraft through the QuadPlane system, providing multirotor-style flight modes for vertical takeoff, landing, and hover operations.

### QSTABILIZE Mode

```cpp
/**
 * @brief VTOL attitude stabilization with manual throttle
 * 
 * @details QSTABILIZE provides multirotor-style attitude stabilization for
 *          VTOL flight phases. Pilot controls desired attitude angles while
 *          maintaining direct throttle authority for vertical position control.
 * 
 * @note VTOL Control Authority:
 *       - Roll: Stabilized roll angle control
 *       - Pitch: Stabilized pitch angle control  
 *       - Yaw: Yaw rate control with heading hold
 *       - Throttle: Direct vertical thrust control
 * 
 * @warning Requires properly configured QuadPlane system for safe operation
 */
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

    /**
     * @brief Execute VTOL stabilized control
     * 
     * @details Processes pilot inputs for VTOL attitude control while
     *          maintaining stability assistance. Handles tailsitter and
     *          traditional QuadPlane configurations appropriately.
     */
    void update() override;

    /**
     * @brief Execute QSTABILIZE control loop
     * 
     * @details Runs VTOL attitude controllers and manages motor outputs
     *          for multirotor-style flight control with stability assistance
     */
    void run() override;

protected:
    /**
     * @brief QSTABILIZE mode entry and VTOL system initialization
     * 
     * @return true if QuadPlane systems ready for VTOL operation
     * 
     * @details Initializes VTOL control systems, motor management, and
     *          attitude control configuration for multirotor operation
     */
    bool _enter() override;

private:
    /**
     * @brief Set tailsitter roll/pitch control mixing
     * 
     * @param[in] roll_input Pilot roll input (-1.0 to 1.0)
     * @param[in] pitch_input Pilot pitch input (-1.0 to 1.0)
     * 
     * @details Handles control mixing for tailsitter aircraft in VTOL mode
     */
    void set_tailsitter_roll_pitch(const float roll_input, const float pitch_input);

    /**
     * @brief Set limited roll/pitch control for conventional QuadPlane
     * 
     * @param[in] roll_input Pilot roll input (-1.0 to 1.0)  
     * @param[in] pitch_input Pilot pitch input (-1.0 to 1.0)
     * 
     * @details Applies appropriate limits and mixing for conventional
     *          QuadPlane configurations in VTOL flight mode
     */
    void set_limited_roll_pitch(const float roll_input, const float pitch_input);
};
```

### QHOVER Mode

```cpp
/**
 * @brief VTOL position hold with altitude control
 * 
 * @details QHOVER provides GPS-based position hold with automatic altitude
 *          control for VTOL operations. Maintains current position while
 *          allowing pilot control of vertical movement and heading.
 * 
 * @note VTOL Position Control:
 *       - Horizontal: GPS position hold with wind compensation
 *       - Vertical: Altitude hold with pilot override
 *       - Yaw: Heading hold with pilot rate control
 */
class ModeQHover : public Mode
{
public:
    Number mode_number() const override { return Number::QHOVER; }
    const char *name() const override { return "QHOVER"; }
    const char *name4() const override { return "QHOV"; }

    bool is_vtol_mode() const override { return true; }
    virtual bool is_vtol_man_mode() const override { return true; }

    /**
     * @brief Execute VTOL hover control
     * 
     * @details Maintains GPS position while processing pilot inputs
     *          for altitude and heading changes. Provides stable
     *          hover platform for VTOL operations.
     */
    void update() override;

    /**
     * @brief Execute QHOVER control loop
     * 
     * @details Runs position control algorithms for GPS-based hover
     *          with wind compensation and pilot input integration
     */
    void run() override;

protected:
    /**
     * @brief QHOVER mode entry and position control initialization
     * 
     * @return true if GPS lock available for position hold
     * 
     * @details Initializes position control target to current location
     *          and configures VTOL systems for hover operations
     */
    bool _enter() override;
};
```

### QRTL Mode (VTOL Return to Launch)

```cpp
/**
 * @brief VTOL return to launch with vertical landing
 * 
 * @details QRTL provides autonomous return to launch location using VTOL
 *          capabilities for both navigation and landing. Includes climb,
 *          horizontal navigation, and vertical descent phases.
 * 
 * @note QRTL Flight Phases:
 *       1. Climb: Vertical climb to safe altitude
 *       2. RTL: Horizontal navigation to home location  
 *       3. Land: Vertical descent and touchdown
 */
class ModeQRTL : public Mode
{
public:
    Number mode_number() const override { return Number::QRTL; }
    const char *name() const override { return "QRTL"; }
    const char *name4() const override { return "QRTL"; }

    bool is_vtol_mode() const override { return true; }

    /**
     * @brief Execute QRTL flight phase control
     * 
     * @details Manages QRTL flight phases including climb, navigation,
     *          and landing based on current position relative to home
     *          and altitude requirements.
     */
    void update() override;

    /**
     * @brief Execute QRTL control loop
     * 
     * @details Runs appropriate controllers for current QRTL phase
     *          including position control, altitude control, and
     *          landing sequence management.
     */
    void run() override;

    bool does_auto_throttle() const override { return true; }

    /**
     * @brief Update target altitude for QRTL operations
     * 
     * @details Manages altitude targets for different QRTL phases
     *          including climb altitude and descent profile
     */
    void update_target_altitude() override;

    /**
     * @brief Check if throttle nudging is allowed in current phase
     * 
     * @return true during climb phase, false during landing
     * 
     * @note Throttle nudging availability depends on QRTL flight phase
     *       and safety considerations
     */
    bool allows_throttle_nudging() const override;

    /**
     * @brief Get VTOL return radius for QRTL switching
     * 
     * @return Radius in meters for QRTL mode activation
     * 
     * @details Used by RTL mode to determine when to switch to QRTL
     *          for VTOL approach and landing operations
     */
    float get_VTOL_return_radius() const;

protected:
    /**
     * @brief QRTL mode entry and navigation initialization
     * 
     * @return true if home location valid and VTOL systems ready
     * 
     * @details Initializes QRTL navigation to home location and
     *          configures VTOL systems for autonomous return flight
     */
    bool _enter() override;

    /**
     * @brief QRTL pre-arm checks (disabled)
     * 
     * @return false - QRTL cannot be armed directly
     * 
     * @note QRTL is intended as a failsafe/return mode and should
     *       not be used for normal takeoff operations
     */
    bool _pre_arm_checks(size_t buflen, char *buffer) const override { return false; }

private:
    /**
     * @brief QRTL flight phase enumeration
     */
    enum class SubMode {
        climb,  ///< Vertical climb to safe altitude phase
        RTL,    ///< Horizontal navigation to home phase
    } submode;
};
```

## Safety-Critical Mode Behaviors

### Failsafe Mode Activation

ArduPlane flight modes integrate comprehensive failsafe mechanisms to ensure safe operation during system failures or emergency conditions.

```mermaid
graph TD
    subgraph "Failsafe Detection"
        A[RC Signal Loss] --> F[Failsafe Evaluation]
        B[GPS Signal Loss] --> F
        C[Battery Critical] --> F
        D[GCS Heartbeat Loss] --> F
        E[EKF Health Failure] --> F
    end
    
    subgraph "Mode-Specific Failsafe Response"
        F --> G{Current Mode}
        
        G -->|Manual/Stabilize| H[Switch to RTL]
        G -->|Auto Mission| I[Continue Mission or RTL]
        G -->|Guided| J[Hold Position or RTL]
        G -->|VTOL Modes| K[QLAND or QRTL]
        G -->|Loiter/Circle| L[Maintain Pattern or RTL]
    end
    
    subgraph "Safety Actions"
        H --> M[Navigate to Home]
        I --> N{Mission Safety}
        J --> O[Emergency Loiter]
        K --> P[Vertical Landing]
        L --> Q[Continue Loiter]
        
        N -->|Safe| R[Continue Mission]
        N -->|Unsafe| S[Immediate RTL]
        
        M --> T[Automatic Landing]
        O --> U[Manual Recovery Required]
        P --> V[VTOL Touchdown]
        Q --> W[Pilot Intervention]
        R --> X[Mission Monitoring]
        S --> T
    end
    
    style A fill:#ffebee
    style B fill:#ffebee  
    style C fill:#ffebee
    style D fill:#ffebee
    style E fill:#ffebee
    style F fill:#fff3e0
    style T fill:#e8f5e8
    style P fill:#e8f5e8
    style V fill:#e8f5e8
```

### Pre-Arm Safety Validation

```cpp
/**
 * @brief Comprehensive pre-arm safety check system
 * 
 * @details The pre-arm check system validates all critical systems and
 *          configurations before allowing vehicle arming. Checks are
 *          organized by priority and system type for systematic validation.
 * 
 * @note Safety Check Categories:
 *       - Hardware: Sensors, actuators, power systems
 *       - Navigation: GPS, compass, EKF health
 *       - Configuration: Parameters, calibration, limits
 *       - Mission: Waypoint validation, takeoff requirements
 */

// Example Pre-Arm Check Implementation
bool Mode::pre_arm_checks(size_t buflen, char *buffer) const
{
    // Common safety checks for all modes
    if (!plane.arming.hardware_safety_check(buflen, buffer)) {
        return false;  // Hardware failure detected
    }
    
    if (!plane.arming.navigation_safety_check(buflen, buffer)) {
        return false;  // Navigation system not ready
    }
    
    if (!plane.arming.configuration_safety_check(buflen, buffer)) {
        return false;  // Invalid configuration parameters
    }
    
    // Mode-specific safety validation
    if (!_pre_arm_checks(buflen, buffer)) {
        return false;  // Mode-specific check failure
    }
    
    return true;  // All safety checks passed
}

// Mode-Specific Pre-Arm Check Examples
bool ModeAuto::_pre_arm_checks(size_t buflen, char *buffer) const
{
    // Validate mission integrity
    if (!plane.mission.has_valid_mission()) {
        hal.util->snprintf(buffer, buflen, "No valid mission loaded");
        return false;
    }
    
    // Check for required takeoff command in VTOL configurations
    if (plane.quadplane.available() && !plane.mission.starts_with_takeoff_cmd()) {
        hal.util->snprintf(buffer, buflen, "Mission must start with takeoff command");
        return false;
    }
    
    // Validate waypoint data
    if (!plane.mission.verify_waypoint_data()) {
        hal.util->snprintf(buffer, buflen, "Invalid waypoint data in mission");
        return false;
    }
    
    return true;
}

bool ModeRTL::_pre_arm_checks(size_t buflen, char *buffer) const
{
    // RTL cannot be armed directly - used only as failsafe mode
    hal.util->snprintf(buffer, buflen, "RTL mode cannot be armed");
    return false;
}

bool ModeGuided::_pre_arm_checks(size_t buflen, char *buffer) const
{
    // Guided mode allows arming with GCS oversight
    return true;
}
```

### Emergency Landing Procedures

```cpp
/**
 * @brief Emergency landing sequence for critical failures
 * 
 * @details Implements emergency landing procedures when normal RTL or
 *          autonomous landing is not possible due to system failures
 *          or environmental conditions.
 * 
 * @warning Emergency landing may result in aircraft damage - use only
 *          when normal recovery procedures are not viable
 */
void emergency_landing_sequence()
{
    // Immediate actions for emergency landing
    
    // 1. Stabilize aircraft attitude
    plane.set_mode(plane.mode_stabilize, ModeReason::EMERGENCY_LANDING);
    
    // 2. Reduce airspeed for minimum impact
    SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0);
    
    // 3. Configure for best glide if possible
    if (plane.ahrs.airspeed_sensor_enabled()) {
        plane.TECS_controller.set_speed_target(plane.aparm.airspeed_min);
    }
    
    // 4. Activate emergency systems
    if (plane.parachute.enabled()) {
        plane.parachute.trigger_release();
    }
    
    // 5. Emergency beacon activation
    plane.emergency_beacon.activate();
    
    // 6. Log emergency event
    plane.logger.Write_Message("EMERGENCY LANDING ACTIVATED");
    
    // 7. Notify ground control
    gcs().send_text(MAV_SEVERITY_EMERGENCY, "Emergency landing sequence active");
}
```

## Code Examples and Usage Patterns

### Mode Initialization and Transition

```cpp
/**
 * @brief Example of proper mode transition with safety validation
 * 
 * @details Demonstrates the correct procedure for changing flight modes
 *          including safety checks, transition validation, and error handling
 */
void example_mode_transition()
{
    // Check if target mode is valid for current conditions
    if (!plane.mode_auto.pre_arm_checks(256, error_buffer)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Auto mode not ready: %s", error_buffer);
        return;
    }
    
    // Attempt mode change with reason logging
    if (!plane.set_mode(plane.mode_auto, ModeReason::GCS_COMMAND)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Failed to change to Auto mode");
        return;
    }
    
    // Confirm successful mode change
    gcs().send_text(MAV_SEVERITY_INFO, "Auto mode active");
    
    // Log mode change for analysis
    plane.logger.Write_Mode(plane.control_mode->mode_number(), ModeReason::GCS_COMMAND);
}

/**
 * @brief Example of mode-specific parameter configuration
 * 
 * @details Shows how to configure mode-specific parameters for
 *          optimal performance in different flight scenarios
 */
void configure_mode_parameters()
{
    // Configure FBWA mode for training operations
    if (plane.control_mode == &plane.mode_fbwa) {
        // Reduce roll limits for gentler training flights
        plane.roll_limit_cd = 3000;  // 30 degrees
        
        // Enable airspeed nudging for instructor override
        plane.airspeed_nudge_cm = 500;  // 5 m/s nudge authority
        
        // Configure TECS for stable flight characteristics  
        plane.TECS_controller.set_speed_target(plane.aparm.airspeed_cruise_cm);
    }
    
    // Configure Auto mode for mission operations
    if (plane.control_mode == &plane.mode_auto) {
        // Enable aggressive navigation for mission efficiency
        plane.g.kff_rudder_mix = 0.5f;
        
        // Configure waypoint acceptance radius
        plane.g.waypoint_radius = 30;  // 30 meter acceptance radius
        
        // Enable terrain following if available
        if (plane.terrain.enabled()) {
            plane.terrain_following = true;
        }
    }
}

/**
 * @brief Example of VTOL mode configuration for QuadPlane operations
 * 
 * @details Demonstrates proper setup of VTOL modes for hybrid aircraft
 *          including transition management and safety parameters
 */
void configure_vtol_modes()
{
    #if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.available()) {
        // Configure QHOVER for stable hover operations
        if (plane.control_mode == &plane.mode_qhover) {
            // Set conservative position control gains
            plane.quadplane.pos_control->set_max_speed_xy(500);  // 5 m/s max
            plane.quadplane.pos_control->set_max_accel_xy(100);  // 1 m/s² max
            
            // Configure altitude hold parameters
            plane.quadplane.pos_control->set_max_speed_z(250);   // 2.5 m/s max
            plane.quadplane.pos_control->set_max_accel_z(250);   // 2.5 m/s² max
        }
        
        // Configure QRTL transition parameters
        if (plane.control_mode == &plane.mode_qrtl) {
            // Set VTOL return radius for transition planning
            plane.quadplane.qrtl_radius = 100;  // 100 meter radius
            
            // Configure climb altitude before horizontal flight
            plane.quadplane.qrtl_alt = 20;  // 20 meter climb altitude
            
            // Enable weathervane for wind handling
            plane.quadplane.weathervane.enable = 1;
        }
    }
    #endif
}
```

### Custom Mode Implementation Example

```cpp
/**
 * @brief Example custom mode implementation
 * 
 * @details Template for implementing custom flight modes with proper
 *          inheritance, safety validation, and integration with ArduPlane
 *          systems. This example shows a simple orbit mode implementation.
 */
class ModeCustomOrbit : public Mode
{
public:
    // Required Mode interface implementation
    Number mode_number() const override { return Number(30); }  // Custom mode number
    const char *name() const override { return "CUSTOM_ORBIT"; }
    const char *name4() const override { return "CORB"; }

    // Mode capability declarations
    bool does_auto_navigation() const override { return true; }
    bool does_auto_throttle() const override { return true; }
    bool allows_throttle_nudging() const override { return true; }

    /**
     * @brief Execute custom orbit control logic
     */
    void update() override {
        // Calculate orbit geometry
        Location orbit_center = get_orbit_center();
        float orbit_radius = get_orbit_radius();
        
        // Update navigation target for circular flight
        Location target_loc = calculate_orbit_target(orbit_center, orbit_radius);
        plane.set_target_location(target_loc);
        
        // Execute standard navigation control
        plane.calc_nav_roll();
        plane.calc_nav_pitch(); 
        plane.calc_throttle();
    }

    /**
     * @brief Execute orbit navigation updates
     */
    void navigate() override {
        // Update orbit progression
        update_orbit_angle();
        
        // Handle orbit direction changes
        if (should_reverse_orbit()) {
            reverse_orbit_direction();
        }
        
        // Standard navigation processing
        plane.nav_controller->update_waypoint(plane.prev_WP_loc, plane.next_WP_loc);
    }

protected:
    /**
     * @brief Custom orbit mode entry validation
     */
    bool _enter() override {
        // Validate GPS availability for orbit navigation
        if (!plane.gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
            return false;
        }
        
        // Initialize orbit parameters
        initialize_orbit_center();
        orbit_angle = 0.0f;
        orbit_direction = 1;  // Clockwise
        
        // Configure navigation for orbit operations
        plane.auto_state.next_wp_crosstrack = false;
        
        return true;
    }

    /**
     * @brief Custom orbit pre-arm safety checks
     */
    bool _pre_arm_checks(size_t buflen, char *buffer) const override {
        // Verify orbit parameters are valid
        if (orbit_radius_m < 30.0f) {
            hal.util->snprintf(buffer, buflen, "Orbit radius too small (min 30m)");
            return false;
        }
        
        if (orbit_radius_m > 1000.0f) {
            hal.util->snprintf(buffer, buflen, "Orbit radius too large (max 1000m)");
            return false;
        }
        
        return true;
    }

private:
    // Orbit state variables
    Location orbit_center_loc;
    float orbit_radius_m = 100.0f;
    float orbit_angle = 0.0f;
    int8_t orbit_direction = 1;

    // Helper methods for orbit calculations
    Location get_orbit_center() const { return orbit_center_loc; }
    float get_orbit_radius() const { return orbit_radius_m; }
    
    Location calculate_orbit_target(const Location& center, float radius) {
        // Calculate target location on orbit circle
        Location target = center;
        target.offset_bearing(orbit_angle * 180.0f / M_PI, radius);
        return target;
    }
    
    void update_orbit_angle() {
        // Progress orbit angle based on groundspeed and radius
        float angular_rate = plane.groundspeed_ms / orbit_radius_m;
        orbit_angle += angular_rate * orbit_direction * plane.scheduler.get_loop_period_s();
        
        // Wrap angle to 0-2π range
        if (orbit_angle > 2 * M_PI) orbit_angle -= 2 * M_PI;
        if (orbit_angle < 0) orbit_angle += 2 * M_PI;
    }
    
    bool should_reverse_orbit() const {
        // Example logic for orbit direction reversal
        return false;  // Implement based on requirements
    }
    
    void reverse_orbit_direction() {
        orbit_direction *= -1;
    }
    
    void initialize_orbit_center() {
        orbit_center_loc = plane.current_loc;
    }
};
```

## Integration with ArduPlane Systems

### Navigation System Integration

Flight modes integrate with ArduPlane's navigation systems including the Extended Kalman Filter (EKF), GPS subsystem, and waypoint management through standardized interfaces.

```cpp
/**
 * @brief Navigation system integration example
 * 
 * @details Shows how flight modes interact with navigation systems
 *          for position estimation, waypoint following, and path planning
 */
void navigation_integration_example()
{
    // Get current navigation state from EKF
    Vector3f position_ned;
    Vector3f velocity_ned;
    if (plane.ahrs.get_relative_position_NED_home(position_ned) &&
        plane.ahrs.get_velocity_NED(velocity_ned)) {
        
        // Use high-quality navigation data for precise control
        update_navigation_targets(position_ned, velocity_ned);
    } else {
        // Fall back to GPS-only navigation
        use_gps_navigation();
    }
    
    // Update waypoint following based on mode requirements
    if (plane.control_mode->does_auto_navigation()) {
        // Calculate cross-track error and navigation commands
        plane.nav_controller->update_waypoint(plane.prev_WP_loc, plane.next_WP_loc);
        
        // Get navigation outputs
        plane.nav_roll_cd = plane.nav_controller->nav_roll_cd();
        plane.nav_pitch_cd = plane.nav_controller->nav_pitch_cd();
        plane.auto_state.wp_bearing_cd = plane.nav_controller->target_bearing_cd();
        plane.auto_state.wp_distance = plane.nav_controller->wp_distance();
    }
}
```

### Safety System Integration

```cpp
/**
 * @brief Safety system integration with flight modes
 * 
 * @details Demonstrates how flight modes coordinate with safety systems
 *          including geofencing, battery monitoring, and failsafe mechanisms
 */
void safety_system_integration()
{
    // Geofence integration
    #if AP_FENCE_ENABLED
    if (plane.fence.enabled() && plane.fence.check_fence_breach()) {
        // Handle geofence breach based on current mode
        if (plane.control_mode->is_guided_mode()) {
            // Guided modes can attempt return to fence
            plane.fence.initiate_fence_action();
        } else {
            // Other modes switch to RTL for fence recovery
            plane.set_mode(plane.mode_rtl, ModeReason::FENCE_BREACHED);
        }
    }
    #endif
    
    // Battery failsafe integration
    if (plane.battery.has_failsafed()) {
        if (plane.control_mode->is_vtol_mode() && plane.quadplane.available()) {
            // VTOL modes can land immediately
            plane.set_mode(plane.mode_qland, ModeReason::BATTERY_FAILSAFE);
        } else {
            // Fixed-wing modes initiate RTL
            plane.set_mode(plane.mode_rtl, ModeReason::BATTERY_FAILSAFE);
        }
    }
    
    // GPS failsafe handling
    if (plane.gps.status() < AP_GPS::GPS_OK_FIX_3D) {
        if (plane.control_mode->does_auto_navigation()) {
            // Navigation modes need GPS - switch to stabilized mode
            plane.set_mode(plane.mode_stabilize, ModeReason::GPS_LOST);
            gcs().send_text(MAV_SEVERITY_WARNING, "GPS lost - switched to Stabilize");
        }
    }
}
```

## Performance Considerations

### Real-Time Execution Requirements

Flight modes must execute within strict timing constraints to maintain stable flight control:

- **Main Loop Rate**: 400Hz (2.5ms period) for primary control functions
- **Navigation Updates**: 50-100Hz for waypoint following and guidance
- **Mode Transitions**: <100ms for safety-critical mode changes
- **Failsafe Response**: <500ms from detection to corrective action

### Memory Usage Optimization

```cpp
/**
 * @brief Memory usage guidelines for flight mode implementation
 * 
 * @details Flight modes must minimize memory usage due to embedded
 *          system constraints. Follow these patterns for efficient
 *          memory management.
 */

// Good: Use stack variables for temporary calculations
void efficient_mode_update() {
    float roll_target = calculate_roll_target();  // Stack allocation
    float pitch_target = calculate_pitch_target();
    
    // Process targets and update controllers
    update_attitude_targets(roll_target, pitch_target);
}

// Good: Use static allocation for persistent mode state
class ModeExample : public Mode {
private:
    struct {
        uint32_t last_update_ms;
        float cached_value;
        bool state_flag;
    } mode_state;  // Static allocation in mode instance
};

// Avoid: Dynamic memory allocation in flight-critical code
void avoid_dynamic_allocation() {
    // Bad - avoid malloc/new in flight code
    // float* temp_array = new float[100];  // Don't do this
    
    // Good - use fixed-size arrays or existing buffers
    float temp_array[100];  // Stack allocation OK for small arrays
}
```

## Testing and Validation

### Software-in-the-Loop (SITL) Testing

```cpp
/**
 * @brief SITL testing framework for flight mode validation
 * 
 * @details Example test procedures for validating flight mode behavior
 *          using the ArduPlane SITL (Software-in-the-Loop) environment
 */

// Example SITL test for Auto mode
void test_auto_mode_mission_execution() {
    // Initialize SITL environment
    sitl_setup();
    
    // Load test mission with waypoints
    load_test_mission("test_missions/basic_navigation.txt");
    
    // Set up test conditions
    set_test_location(LOCATION_CMAC);  // Canberra test location
    set_wind_conditions(5.0f, 180.0f);  // 5 m/s from south
    
    // Execute mode change to Auto
    mavlink_command_long_t cmd;
    cmd.command = MAV_CMD_DO_SET_MODE;
    cmd.param1 = MAV_MODE_AUTO_ARMED;
    send_mavlink_command(cmd);
    
    // Validate mode change successful
    assert(plane.control_mode == &plane.mode_auto);
    
    // Run mission and validate waypoint following
    run_mission_test(300.0f);  // 5 minute test duration
    
    // Verify mission completion
    assert(plane.mission.state() == AP_Mission::MISSION_COMPLETE);
    
    // Validate navigation accuracy
    assert(plane.auto_state.wp_distance < 30.0f);  // Within 30m of final waypoint
}

// Example Hardware-in-the-Loop (HIL) test
void test_rtl_mode_failsafe_response() {
    // Set up HIL environment with real flight controller
    hil_setup();
    
    // Simulate RC signal loss
    simulate_rc_failure();
    
    // Verify RTL mode activation
    wait_for_mode_change(MODE_RTL, 5000);  // 5 second timeout
    assert(plane.control_mode == &plane.mode_rtl);
    
    // Validate RTL navigation to home
    Location home_loc = plane.ahrs.get_home();
    run_rtl_test(home_loc);
    
    // Verify automatic landing sequence
    assert(plane.landing.is_flaring() || plane.landing.is_on_approach());
}
```

## Troubleshooting and Diagnostics

### Common Mode Transition Issues

```cpp
/**
 * @brief Diagnostic functions for flight mode troubleshooting
 * 
 * @details Provides systematic approach to diagnosing mode transition
 *          failures and flight mode operational issues
 */
void diagnose_mode_transition_failure(Mode* target_mode)
{
    // Check basic system readiness
    if (!plane.arming.is_armed()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Mode change failed: Vehicle not armed");
        return;
    }
    
    // Verify target mode pre-arm checks
    char error_buffer[256];
    if (!target_mode->pre_arm_checks(sizeof(error_buffer), error_buffer)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: %s", error_buffer);
        return;
    }
    
    // Check mode-specific requirements
    if (target_mode == &plane.mode_auto) {
        if (!plane.mission.has_valid_mission()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Auto mode requires valid mission");
        }
        if (plane.quadplane.available() && !plane.mission.starts_with_takeoff_cmd()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "QuadPlane Auto requires takeoff command");
        }
    }
    
    if (target_mode->is_vtol_mode() && !plane.quadplane.available()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "VTOL mode requires QuadPlane configuration");
    }
    
    // Check navigation prerequisites
    if (target_mode->does_auto_navigation()) {
        if (plane.gps.status() < AP_GPS::GPS_OK_FIX_3D) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Navigation mode requires GPS lock");
        }
        if (!plane.ahrs.initialised()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Navigation requires AHRS initialization");
        }
    }
}

/**
 * @brief Flight mode performance monitoring
 * 
 * @details Monitors flight mode performance metrics and reports
 *          anomalies that may indicate configuration or system issues
 */
void monitor_mode_performance()
{
    // Monitor control loop timing
    uint32_t loop_time_us = plane.scheduler.get_last_loop_time_s() * 1000000;
    if (loop_time_us > 3000) {  // >3ms indicates timing issues
        gcs().send_text(MAV_SEVERITY_WARNING, "Control loop slow: %u us", loop_time_us);
    }
    
    // Monitor navigation performance
    if (plane.control_mode->does_auto_navigation()) {
        float cross_track_error = plane.nav_controller->crosstrack_error();
        if (fabsf(cross_track_error) > 100.0f) {  // >100m cross-track error
            gcs().send_text(MAV_SEVERITY_INFO, "High cross-track error: %.1fm", cross_track_error);
        }
        
        // Monitor waypoint progress
        if (plane.auto_state.wp_distance > 0 && plane.groundspeed_ms > 5.0f) {
            float eta_seconds = plane.auto_state.wp_distance / plane.groundspeed_ms;
            if (eta_seconds > 300.0f) {  // >5 minutes to waypoint
                gcs().send_text(MAV_SEVERITY_INFO, "Waypoint ETA: %.1f min", eta_seconds / 60.0f);
            }
        }
    }
    
    // Monitor VTOL performance
    #if HAL_QUADPLANE_ENABLED
    if (plane.control_mode->is_vtol_mode() && plane.quadplane.available()) {
        Vector3f pos_error = plane.quadplane.pos_control->get_pos_error();
        if (pos_error.length() > 10.0f) {  // >10m position error
            gcs().send_text(MAV_SEVERITY_INFO, "VTOL position error: %.1fm", pos_error.length());
        }
    }
    #endif
}
```

## Conclusion

The ArduPlane flight mode system provides a comprehensive and flexible framework for autonomous and manual aircraft control. This API reference documents the complete interface for integrating with, extending, and customizing flight mode behavior.

**Key Design Principles:**
- **Safety First**: All modes implement comprehensive safety validation and failsafe integration
- **Modular Architecture**: Clean inheritance hierarchy enables easy customization and extension
- **Real-time Performance**: Optimized for deterministic execution in embedded environments
- **VTOL Integration**: Seamless support for hybrid fixed-wing/multirotor aircraft configurations

**For Further Information:**
- Review individual mode source files in `ArduPlane/mode_*.cpp` for implementation details
- Consult ArduPlane parameter documentation for mode-specific configuration options
- Use SITL environment for safe testing of mode behavior and custom implementations
- Reference safety system documentation for comprehensive failsafe behavior understanding

---
*This documentation is generated for the ArduPlane flight mode system. For the latest updates and additional information, refer to the official ArduPilot documentation at ardupilot.org.*