# ArduSub Flight Mode System API Reference

## Overview

The ArduSub flight mode system provides comprehensive underwater vehicle control through a polymorphic class hierarchy based on the abstract `Mode` base class. This system implements 11 distinct flight modes ranging from manual pilot control to fully autonomous mission execution, each optimized for specific underwater navigation scenarios.

The mode system architecture enables dynamic flight mode switching with comprehensive safety validation, GPS and altitude requirements checking, and seamless integration with ArduSub's navigation and control subsystems. All modes inherit from the common `Mode` base class while implementing vehicle-specific behaviors through virtual method overrides.

## Architecture

The flight mode system employs a hierarchical class design with inheritance relationships optimized for code reuse and maintainable implementations:

```mermaid
classDiagram
    class Mode {
        <<abstract>>
        +Number mode_number
        +bool init(bool ignore_checks)*
        +void run()*
        +bool requires_GPS()*
        +bool requires_altitude()*
        +bool allows_arming(bool from_gcs)*
        +bool is_autopilot()*
        +bool in_guided_mode()
        +get_pilot_desired_angle_rates()
        +set_mode()
        +gcs()
    }
    
    class ModeManual {
        +void run()
        +bool init(bool ignore_checks)
        +bool requires_GPS() false
        +bool requires_altitude() false
        +bool allows_arming() true
        +bool is_autopilot() false
    }
    
    class ModeAcro {
        +void run()
        +bool init(bool ignore_checks)
        +bool requires_GPS() false
        +bool requires_altitude() false
        +bool allows_arming() true
        +bool is_autopilot() false
    }
    
    class ModeStabilize {
        +void run()
        +bool init(bool ignore_checks)
        +bool requires_GPS() false
        +bool requires_altitude() false
        +bool allows_arming() true
        +bool is_autopilot() false
    }
    
    class ModeAlthold {
        +void run()
        +bool init(bool ignore_checks)
        +bool requires_GPS() false
        +bool requires_altitude() true
        +bool allows_arming() true
        +bool is_autopilot() false
        +void control_depth()
    }
    
    class ModeSurftrak {
        +void run()
        +bool init(bool ignore_checks)
        +float get_rangefinder_target_cm()
        +bool set_rangefinder_target_cm(float)
        -void reset()
        -void control_range()
        -void update_surface_offset()
    }
    
    class ModeGuided {
        +void run()
        +bool init(bool ignore_checks)
        +bool requires_GPS() true
        +bool requires_altitude() true
        +bool allows_arming() true
        +bool is_autopilot() true
        +bool in_guided_mode() true
        +guided_set_destination()
        +guided_set_velocity()
        +guided_set_angle()
    }
    
    class ModeAuto {
        +void run()
        +bool init(bool ignore_checks)
        +bool requires_GPS() true
        +bool requires_altitude() true
        +bool allows_arming() true
        +bool is_autopilot() true
        +auto_wp_start()
        +auto_circle_start()
        +auto_loiter_start()
    }
    
    class ModePoshold {
        +void run()
        +bool init(bool ignore_checks)
        +bool requires_GPS() true
        +bool requires_altitude() true
        +bool allows_arming() true
        +bool is_autopilot() true
        -void control_horizontal()
    }
    
    Mode <|-- ModeManual
    Mode <|-- ModeAcro
    Mode <|-- ModeStabilize
    Mode <|-- ModeAlthold
    Mode <|-- ModeGuided
    Mode <|-- ModePoshold
    Mode <|-- ModeCircle
    Mode <|-- ModeSurface
    Mode <|-- ModeMotordetect
    ModeAlthold <|-- ModeSurftrak
    ModeAlthold <|-- ModePoshold
    ModeGuided <|-- ModeAuto
```

### Mode State Machine

The flight mode system implements comprehensive state validation and transition logic:

```mermaid
stateDiagram-v2
    [*] --> ModeValidation: Mode Change Request
    
    ModeValidation --> GPSCheck: Validate Mode Number
    GPSCheck --> AltitudeCheck: GPS Requirements Met
    GPSCheck --> ModeReject: GPS Required but Unavailable
    
    AltitudeCheck --> ModeInit: Altitude Requirements Met
    AltitudeCheck --> ModeReject: Altitude Required but Unavailable
    
    ModeInit --> ModeActive: Initialization Successful
    ModeInit --> ModeReject: Initialization Failed
    
    ModeActive --> ModeRun: Mode Operational
    ModeRun --> ModeValidation: New Mode Request
    ModeRun --> ModeExit: System Shutdown
    
    ModeReject --> [*]: Mode Change Failed
    ModeExit --> [*]: Clean Shutdown
    
    state ModeActive {
        [*] --> RunPreChecks
        RunPreChecks --> ExecuteMode: Safety Checks Pass
        ExecuteMode --> UpdateOutputs: Control Logic Complete
        UpdateOutputs --> RunPreChecks: Next Cycle
    }
```

## Core Classes and Interfaces

### Mode Base Class

The `Mode` class serves as the abstract base for all flight mode implementations, defining the common interface and lifecycle management for underwater vehicle control modes.

**Source:** `/ArduSub/mode.h:36-122`

```cpp
/**
 * @brief Abstract base class for all ArduSub flight modes
 * 
 * @details Provides the core interface and common functionality for all flight modes.
 *          Each concrete mode inherits from this class and implements mode-specific
 *          behavior through virtual method overrides. The class manages mode lifecycle,
 *          safety validation, and integration with ArduSub's control systems.
 * 
 * @note This class cannot be instantiated directly - use concrete mode implementations
 * @warning Mode switching validation is critical for underwater vehicle safety
 */
class Mode {
public:
    /**
     * @brief Flight mode enumeration defining all supported modes
     * 
     * @details Enumeration of all supported flight modes with their numeric identifiers.
     *          Mode numbers are used for MAVLink communication and parameter storage.
     */
    enum class Number : uint8_t {
        STABILIZE =     0,  ///< Manual angle with manual depth/throttle
        ACRO =          1,  ///< Manual body-frame angular rate with manual depth/throttle  
        ALT_HOLD =      2,  ///< Manual angle with automatic depth/throttle
        AUTO =          3,  ///< Fully automatic waypoint control using mission commands
        GUIDED =        4,  ///< Fully automatic control using GCS immediate commands
        CIRCLE =        7,  ///< Automatic circular flight with automatic throttle
        SURFACE =       9,  ///< Automatically return to surface, pilot maintains horizontal control
        POSHOLD =      16,  ///< Automatic position hold with manual override
        MANUAL =       19,  ///< Pass-through input with no stabilization
        MOTOR_DETECT = 20,  ///< Automatically detect motors orientation
        SURFTRAK =     21   ///< Track distance above seafloor (hold range)
    };

    /**
     * @brief Initialize the flight mode
     * 
     * @details Performs mode-specific initialization including controller setup,
     *          target initialization, and safety system configuration. Called
     *          during mode transitions to prepare the mode for operation.
     * 
     * @param[in] ignore_checks Skip safety validation checks if true
     * @return true if initialization successful, false on failure
     * 
     * @note Called exactly once per mode transition
     * @warning Initialization failure prevents mode activation
     */
    virtual bool init(bool ignore_checks) { return true; }

    /**
     * @brief Execute the flight mode control loop
     * 
     * @details Core control loop implementation called at 100Hz or higher.
     *          Processes pilot inputs, updates control targets, and generates
     *          motor commands based on mode-specific control algorithms.
     * 
     * @note Called continuously while mode is active
     * @warning Must complete within real-time constraints (typically <10ms)
     */
    virtual void run() = 0;

    /**
     * @brief Check if mode requires GPS positioning
     * 
     * @details Indicates whether the mode requires valid GPS position data
     *          for safe operation. Used by mode transition validation to
     *          prevent switching to GPS-dependent modes without position fix.
     * 
     * @return true if GPS position required, false otherwise
     * 
     * @note Used for pre-flight validation during mode switching
     * @warning GPS-dependent modes cannot operate safely without position data
     */
    virtual bool requires_GPS() const = 0;

    /**
     * @brief Check if mode requires altitude estimation
     * 
     * @details Indicates whether the mode requires valid altitude/depth data
     *          for safe operation. Used by mode transition validation to
     *          prevent switching to altitude-dependent modes without depth sensors.
     * 
     * @return true if altitude/depth data required, false otherwise
     * 
     * @note Typically requires barometer or pressure sensor for depth control
     * @warning Altitude-dependent modes cannot maintain depth without sensors
     */
    virtual bool requires_altitude() const = 0;

    /**
     * @brief Check if mode allows vehicle arming
     * 
     * @details Determines whether the vehicle can be armed in this mode.
     *          Some modes may restrict arming for safety reasons or due to
     *          incomplete initialization requirements.
     * 
     * @param[in] from_gcs true if arming request originated from ground control station
     * @return true if arming allowed in this mode, false otherwise
     * 
     * @note Controls motor arming capability per flight mode
     * @warning Prevents accidental motor activation in unsafe modes
     */
    virtual bool allows_arming(bool from_gcs) const = 0;

    /**
     * @brief Check if mode operates as an autopilot
     * 
     * @details Indicates whether the mode provides autonomous control without
     *          continuous pilot input. Used for flight mode classification
     *          and notification system updates.
     * 
     * @return true if mode is autonomous, false if manual
     * 
     * @note Affects notification LED patterns and ground station displays
     */
    virtual bool is_autopilot() const { return false; }

    /**
     * @brief Check if mode accepts guided control commands
     * 
     * @details Indicates whether the mode can accept real-time guidance commands
     *          from ground control stations or companion computers during flight.
     * 
     * @return true if guided commands accepted, false otherwise
     * 
     * @note Only Guided and Auto modes typically return true
     */
    virtual bool in_guided_mode() const { return false; }

    /**
     * @brief Get mode name string
     * 
     * @details Returns human-readable mode name for logging and display purposes.
     *          Used in ground control station displays and telemetry messages.
     * 
     * @return Null-terminated mode name string
     * 
     * @note String must remain valid for object lifetime
     */
    virtual const char *name() const = 0;

    /**
     * @brief Get abbreviated mode name string
     * 
     * @details Returns 4-character abbreviated mode name for displays with
     *          limited space such as OSD overlays and compact telemetry.
     * 
     * @return Null-terminated 4-character mode abbreviation
     * 
     * @note Limited to exactly 4 characters for display compatibility
     */
    virtual const char *name4() const = 0;

    /**
     * @brief Get mode enumeration number
     * 
     * @details Returns the unique numeric identifier for this mode used in
     *          MAVLink messages, parameter storage, and mode switching logic.
     * 
     * @return Mode enumeration value
     * 
     * @note Must match Mode::Number enumeration values
     */
    virtual Mode::Number number() const = 0;

    /**
     * @brief Convert pilot RC inputs to desired angular rates
     * 
     * @details Transforms pilot stick inputs into desired roll, pitch, and yaw rates
     *          with expo curves, rate limiting, and acro trainer leveling. Implements
     *          safety limits and provides consistent feel across flight modes.
     * 
     * @param[in]  roll_in   Pilot roll input in PWM units (-4500 to 4500)
     * @param[in]  pitch_in  Pilot pitch input in PWM units (-4500 to 4500)  
     * @param[in]  yaw_in    Pilot yaw input in PWM units (-4500 to 4500)
     * @param[out] roll_out  Desired roll rate in degrees/second
     * @param[out] pitch_out Desired pitch rate in degrees/second
     * @param[out] yaw_out   Desired yaw rate in degrees/second
     * 
     * @note Applies exponential curves, rate limits, and trainer mode leveling
     * @warning Rate outputs must be validated before motor command generation
     */
    void get_pilot_desired_angle_rates(int16_t roll_in, int16_t pitch_in, int16_t yaw_in, 
                                     float &roll_out, float &pitch_out, float &yaw_out);

    /**
     * @brief Switch to specified flight mode
     * 
     * @details Initiates mode transition with comprehensive safety validation.
     *          Checks GPS and altitude requirements, performs pre-arm validation,
     *          and handles initialization. Provides detailed error reporting on failure.
     * 
     * @param[in] mode   Target mode enumeration
     * @param[in] reason Reason for mode change (logging/telemetry)
     * @return true if mode change successful, false on validation failure
     * 
     * @note Validation includes GPS, altitude, and mode-specific requirements
     * @warning Failed mode changes maintain current mode for safety
     */
    bool set_mode(Mode::Number mode, ModeReason reason);

    /**
     * @brief Get ground control system interface
     * 
     * @details Provides access to the GCS communication subsystem for
     *          telemetry transmission, parameter updates, and status reporting.
     * 
     * @return Reference to GCS_Sub communication interface
     * 
     * @note Used for mode-specific telemetry and error reporting
     */
    GCS_Sub &gcs();

protected:
    // Navigation and control references for derived classes
    Parameters &g;                    ///< Main parameter group reference
    ParametersG2 &g2;                ///< Secondary parameter group reference  
    AP_InertialNav &inertial_nav;    ///< Inertial navigation system reference
    AP_AHRS &ahrs;                   ///< Attitude and heading reference system
    AP_Motors6DOF &motors;           ///< 6-DOF motor control system reference
    AC_PosControl *position_control;  ///< Position controller instance
    AC_AttitudeControl_Sub *attitude_control; ///< Attitude controller instance
    
    // RC channel references
    RC_Channel *&channel_roll;       ///< Roll control channel reference
    RC_Channel *&channel_pitch;      ///< Pitch control channel reference
    RC_Channel *&channel_throttle;   ///< Throttle control channel reference
    RC_Channel *&channel_yaw;        ///< Yaw control channel reference
    RC_Channel *&channel_forward;    ///< Forward control channel reference
    RC_Channel *&channel_lateral;    ///< Lateral control channel reference
    
    float &G_Dt;                     ///< Loop delta time reference

    /**
     * @brief Execute autopilot-specific control logic
     * 
     * @details Override point for autonomous modes to implement autopilot
     *          control algorithms. Called by run() method in autopilot modes.
     * 
     * @note Default implementation is empty for manual modes
     */
    virtual void run_autopilot() {}

    /**
     * @brief Check if vehicle is disarmed or landed
     * 
     * @details Utility method to determine vehicle state for mode-specific
     *          logic such as throttle management and control initialization.
     * 
     * @return true if disarmed or landed, false if armed and airborne
     * 
     * @note Used for motor spool state management and control initialization
     */
    bool is_disarmed_or_landed() const;

    /**
     * @brief Execute horizontal control during landing
     * 
     * @details Implements horizontal position control during autonomous landing
     *          sequences. Maintains position stability while altitude control
     *          manages descent rate.
     * 
     * @note Called by modes supporting autonomous landing
     */
    void land_run_horizontal_control();

    /**
     * @brief Execute vertical control during landing
     * 
     * @details Implements controlled descent during autonomous landing with
     *          configurable descent rate and ground contact detection.
     * 
     * @param[in] pause_descent Temporarily halt descent if true
     * 
     * @note Integrates with landing detection and ground contact sensing
     * @warning Descent rate limits prevent hard impacts with seafloor
     */
    void land_run_vertical_control(bool pause_descent = false);
};
```

## Concrete Mode Implementations

### Manual Mode

Manual mode provides direct pilot control over all vehicle axes without any stabilization assistance, implementing pure pass-through control for maximum pilot authority.

**Source:** `/ArduSub/mode.h:124-142`, `/ArduSub/mode_manual.cpp`

```cpp
/**
 * @brief Manual flight mode with direct pilot control
 * 
 * @details Provides completely manual control where pilot inputs are passed
 *          directly to motors without any stabilization or assistance. This mode
 *          offers maximum pilot authority but requires skilled underwater piloting.
 * 
 * @warning Requires experienced pilot - no stabilization assistance provided
 * @note Does not require GPS or altitude sensors for operation
 */
class ModeManual : public Mode {
public:
    /**
     * @brief Initialize manual mode
     * 
     * @details Sets up manual mode by configuring neutral control positions
     *          and initializing position control targets for telemetry reporting.
     *          Prevents chaotic behavior by centering attitude controls.
     * 
     * @param[in] ignore_checks Unused in manual mode
     * @return Always returns true - manual mode cannot fail initialization
     * 
     * @note Sets attitude controls to neutral to prevent erratic movement
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief Execute manual control loop
     * 
     * @details Processes pilot inputs and sends them directly to motor outputs
     *          with minimal processing. Handles disarmed state by stopping
     *          motors and relaxing attitude controllers.
     * 
     * @note Called at 100Hz - must complete within 10ms for real-time operation
     * @warning Direct control - pilot responsible for all vehicle stability
     */
    void run() override;
    
    bool requires_GPS() const override { return false; }
    bool requires_altitude() const override { return false; }  
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return false; }

protected:
    const char *name() const override { return "MANUAL"; }
    const char *name4() const override { return "MANU"; }
    Mode::Number number() const override { return Mode::Number::MANUAL; }
};
```

### Acro Mode

Acro (aerobatic) mode provides manual angular rate control with optional trainer assistance, allowing precise maneuvering while maintaining some stability aids.

**Source:** `/ArduSub/mode.h:145-165`

```cpp
/**
 * @brief Acrobatic flight mode with rate control
 * 
 * @details Provides manual control of vehicle angular rates (roll, pitch, yaw)
 *          rather than angles, enabling aggressive maneuvering and aerobatic
 *          flight. Includes trainer mode for learning assistance and angle limiting.
 * 
 * @note Requires pilot experience but offers more stability than manual mode
 * @warning Trainer mode limits can be disabled - use caution in confined spaces
 */
class ModeAcro : public Mode {
public:
    /**
     * @brief Initialize acro mode
     * 
     * @details Initializes acro mode with current attitude as reference and
     *          prepares trainer assistance systems if enabled. Sets up
     *          rate controllers for responsive angular rate control.
     * 
     * @param[in] ignore_checks Unused in acro mode  
     * @return Always returns true - acro mode initialization cannot fail
     * 
     * @note Trainer mode parameters affect initialization behavior
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief Execute acro control loop
     * 
     * @details Processes pilot angular rate inputs through get_pilot_desired_angle_rates()
     *          and commands attitude controller to maintain requested rates.
     *          Implements trainer mode leveling assistance when enabled.
     * 
     * @note Trainer mode provides automatic leveling assistance for learning
     * @warning Aggressive rates possible - ensure adequate operating space
     */
    void run() override;
    
    bool requires_GPS() const override { return false; }
    bool requires_altitude() const override { return false; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return false; }

protected:
    const char *name() const override { return "ACRO"; }
    const char *name4() const override { return "ACRO"; }
    Mode::Number number() const override { return Mode::Number::ACRO; }
};
```

### Stabilize Mode

Stabilize mode provides angle-based control with automatic attitude stabilization, offering good stability while allowing manual depth control.

**Source:** `/ArduSub/mode.h:168-188`

```cpp
/**
 * @brief Stabilized flight mode with angle control
 * 
 * @details Provides manual angle control with automatic stabilization and
 *          manual depth/throttle control. The attitude controller maintains
 *          commanded angles while pilot retains depth authority.
 * 
 * @note Excellent mode for learning underwater vehicle operation
 * @warning Still requires manual depth control - monitor depth carefully
 */
class ModeStabilize : public Mode {
public:
    /**
     * @brief Initialize stabilize mode
     * 
     * @details Initializes attitude controllers and sets current attitude
     *          as initial target. Prepares stabilization systems for
     *          angle-based control with smooth transitions.
     * 
     * @param[in] ignore_checks Unused in stabilize mode
     * @return Always returns true - stabilize mode initialization cannot fail
     * 
     * @note Current attitude becomes initial angle target
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief Execute stabilize control loop
     * 
     * @details Processes pilot angle inputs and maintains commanded attitudes
     *          using attitude controller. Provides automatic stabilization
     *          while allowing manual depth and throttle control.
     * 
     * @note Attitude controller automatically corrects for disturbances
     * @warning Pilot must monitor and control depth manually
     */
    void run() override;
    
    bool requires_GPS() const override { return false; }
    bool requires_altitude() const override { return false; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return false; }

protected:
    const char *name() const override { return "STABILIZE"; }
    const char *name4() const override { return "STAB"; }
    Mode::Number number() const override { return Mode::Number::STABILIZE; }
};
```

### Altitude Hold Mode

Altitude Hold mode combines manual attitude control with automatic depth maintenance, providing hands-off depth control for extended operations.

**Source:** `/ArduSub/mode.h:191-215`

```cpp
/**
 * @brief Altitude hold mode with automatic depth control
 * 
 * @details Provides manual angle control with automatic depth/throttle control.
 *          Maintains commanded depth using pressure sensor feedback while
 *          allowing full manual control of roll, pitch, and yaw attitudes.
 * 
 * @note Requires pressure sensor for depth control functionality
 * @warning Depth control accuracy depends on sensor calibration and water conditions
 */
class ModeAlthold : public Mode {
public:
    /**
     * @brief Initialize altitude hold mode
     * 
     * @details Initializes attitude and position controllers, captures current
     *          depth as target, and prepares depth control systems for operation.
     *          Validates pressure sensor availability for depth control.
     * 
     * @param[in] ignore_checks Skip depth sensor validation if true
     * @return true if depth sensors available, false on sensor failure
     * 
     * @note Current depth becomes initial depth target
     * @warning Requires functioning pressure sensor for safe operation
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief Execute altitude hold control loop
     * 
     * @details Processes pilot attitude inputs while maintaining automatic
     *          depth control. Runs depth control algorithm and manages
     *          throttle outputs to maintain commanded depth.
     * 
     * @note Depth control runs continuously while mode is active
     * @warning Monitor depth accuracy and adjust targets as needed
     */
    void run() override;
    
    bool requires_GPS() const override { return false; }
    bool requires_altitude() const override { return true; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return false; }

    /**
     * @brief Execute depth control algorithm
     * 
     * @details Implements depth control using position controller to maintain
     *          commanded depth. Handles pilot depth input and automatic
     *          depth maintenance with configurable control parameters.
     * 
     * @note Called by run() method for depth management
     * @warning Depth control performance depends on vehicle ballast and buoyancy
     */
    void control_depth();

protected:
    /**
     * @brief Pre-execution setup for altitude hold
     * 
     * @details Performs pre-loop setup including input processing and
     *          controller preparation before main control execution.
     * 
     * @note Called before main control loop execution
     */
    void run_pre();

    /**
     * @brief Post-execution cleanup for altitude hold
     * 
     * @details Performs post-loop cleanup including output limiting and
     *          state updates after main control execution.
     * 
     * @note Called after main control loop execution
     */
    void run_post();

    const char *name() const override { return "ALT_HOLD"; }
    const char *name4() const override { return "ALTH"; }
    Mode::Number number() const override { return Mode::Number::ALT_HOLD; }
};
```

### Surface Tracking Mode

Surface tracking mode extends altitude hold with rangefinder-based distance control above the seafloor or underwater obstacles.

**Source:** `/ArduSub/mode.h:218-248`

```cpp
/**
 * @brief Surface tracking mode with rangefinder distance control
 * 
 * @details Extends altitude hold mode with rangefinder-based terrain following.
 *          Maintains constant distance above seafloor or obstacles using
 *          downward-facing rangefinder for precise altitude control.
 * 
 * @note Requires functioning rangefinder for distance measurement
 * @warning Rangefinder accuracy critical for safe terrain following
 */
class ModeSurftrak : public ModeAlthold {
public:
    ModeSurftrak();

    /**
     * @brief Initialize surface tracking mode
     * 
     * @details Initializes altitude hold functionality plus rangefinder-based
     *          terrain following. Validates rangefinder availability and
     *          configures distance tracking parameters.
     * 
     * @param[in] ignore_checks Skip rangefinder validation if true
     * @return true if rangefinder available and initialized successfully
     * 
     * @note Inherits altitude hold initialization plus rangefinder setup
     * @warning Requires functioning rangefinder for safe operation
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief Execute surface tracking control loop
     * 
     * @details Combines altitude hold control with rangefinder-based distance
     *          control. Maintains specified distance above detected surfaces
     *          while providing manual attitude control.
     * 
     * @note Updates surface offset continuously during operation
     * @warning Monitor rangefinder readings for terrain following accuracy
     */
    void run() override;

    /**
     * @brief Get current rangefinder target distance
     * 
     * @details Returns the currently configured target distance above
     *          detected surface in centimeters.
     * 
     * @return Target distance in centimeters above surface
     * 
     * @note Used for telemetry and parameter verification
     */
    float get_rangefinder_target_cm() const WARN_IF_UNUSED { return rangefinder_target_cm; }

    /**
     * @brief Set rangefinder target distance
     * 
     * @details Configures target distance above detected surface with
     *          validation of acceptable range limits for safe operation.
     * 
     * @param[in] target_cm Target distance in centimeters (positive values only)
     * @return true if target accepted, false if out of valid range
     * 
     * @note Target distance must be within configured minimum/maximum limits
     * @warning Ensure target distance provides adequate obstacle clearance
     */
    bool set_rangefinder_target_cm(float target_cm);

protected:
    const char *name() const override { return "SURFTRAK"; }
    const char *name4() const override { return "STRK"; }
    Mode::Number number() const override { return Mode::Number::SURFTRAK; }

private:
    /**
     * @brief Reset surface tracking state
     * 
     * @details Resets internal tracking state including pilot control
     *          detection and reference positions for clean initialization.
     * 
     * @note Called during mode initialization and target changes
     */
    void reset();

    /**
     * @brief Execute rangefinder-based distance control
     * 
     * @details Implements distance control algorithm using rangefinder data
     *          to maintain specified distance above detected surfaces.
     * 
     * @note Core terrain following algorithm implementation
     * @warning Distance control performance depends on rangefinder accuracy
     */
    void control_range();

    /**
     * @brief Update surface offset calculations
     * 
     * @details Updates internal calculations for surface offset compensation
     *          including drift correction and reference position updates.
     * 
     * @note Maintains accurate surface tracking during vehicle movement
     */
    void update_surface_offset();

    float rangefinder_target_cm;        ///< Target distance above surface in cm
    bool pilot_in_control;              ///< True when pilot controlling depth manually
    float pilot_control_start_z_cm;     ///< Depth when pilot took control
};
```

### Guided Mode

Guided mode provides programmatic control interface for external systems to command vehicle movement with real-time target updates.

**Source:** `/ArduSub/mode.h:250-300`, `/ArduSub/mode_guided.cpp`

```cpp
/**
 * @brief Guided flight mode for external control systems
 * 
 * @details Provides programmatic interface for ground control stations and
 *          companion computers to command vehicle movement with real-time
 *          target updates. Supports position, velocity, and attitude control.
 * 
 * @note Requires GPS and altitude sensors for position-based guidance
 * @warning External system must provide continuous command updates
 */
class ModeGuided : public Mode {
public:
    /**
     * @brief Initialize guided mode
     * 
     * @details Initializes guided mode with position control as default sub-mode.
     *          Validates GPS and altitude requirements, configures waypoint
     *          navigation, and prepares for external command reception.
     * 
     * @param[in] ignore_checks Skip GPS/altitude validation if true
     * @return true if initialization successful, false on validation failure
     * 
     * @note Starts in position control sub-mode by default
     * @warning Requires valid GPS position and altitude for safe operation
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief Execute guided control loop
     * 
     * @details Executes appropriate control sub-mode based on current guidance
     *          type. Handles position, velocity, position-velocity, and angle
     *          control modes with timeout monitoring for command updates.
     * 
     * @note Sub-mode selection depends on most recent guidance command
     * @warning Command timeouts trigger failsafe actions for safety
     */
    void run() override;
    
    bool requires_GPS() const override { return true; }
    bool requires_altitude() const override { return true; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return true; }
    bool in_guided_mode() const override { return true; }

    /**
     * @brief Check guided mode operational limits
     * 
     * @details Validates current position and time against configured guided
     *          mode limits including horizontal distance, altitude bounds,
     *          and maximum operation time.
     * 
     * @return true if within operational limits, false if limits exceeded
     * 
     * @note Prevents guided mode operation outside safe boundaries
     * @warning Limit violations trigger automatic safety responses
     */
    bool guided_limit_check();

    /**
     * @brief Initialize guided mode time and position limits
     * 
     * @details Captures current time and position as reference for guided
     *          mode operational limits. Sets baseline for timeout and
     *          distance limit calculations.
     * 
     * @note Called when entering guided mode or resetting limits
     */
    void guided_limit_init_time_and_pos();

    /**
     * @brief Set attitude control target with climb rate
     * 
     * @details Commands vehicle to maintain specified attitude quaternion
     *          with optional climb rate control and yaw rate override.
     *          Provides direct attitude control for advanced operations.
     * 
     * @param[in] q Desired attitude quaternion
     * @param[in] climb_rate_cms Climb rate in cm/s (positive up)
     * @param[in] use_yaw_rate Use yaw_rate_rads instead of quaternion yaw
     * @param[in] yaw_rate_rads Yaw rate in radians/second
     * 
     * @note Attitude control bypasses position controllers
     * @warning Ensure attitude commands are safe for current vehicle state
     */
    void guided_set_angle(const Quaternion &q, float climb_rate_cms, 
                         bool use_yaw_rate, float yaw_rate_rads);

    /**
     * @brief Set attitude control target with altitude
     * 
     * @details Commands vehicle to maintain specified attitude quaternion
     *          with automatic altitude hold at current depth.
     * 
     * @param[in] q Desired attitude quaternion  
     * @param[in] climb_rate_cms Climb rate in cm/s (positive up)
     * 
     * @note Simpler interface for attitude control with altitude hold
     */
    void guided_set_angle(const Quaternion& q, float climb_rate_cms);

    /**
     * @brief Configure guided mode operational limits
     * 
     * @details Sets operational boundaries for guided mode including timeout,
     *          altitude limits, and horizontal distance constraints for
     *          safe autonomous operation.
     * 
     * @param[in] timeout_ms Maximum operation time in milliseconds
     * @param[in] alt_min_cm Minimum altitude in cm above home
     * @param[in] alt_max_cm Maximum altitude in cm above home  
     * @param[in] horiz_max_cm Maximum horizontal distance in cm from start position
     * 
     * @note Zero values disable specific limits
     * @warning Limits critical for preventing loss of vehicle control
     */
    void guided_limit_set(uint32_t timeout_ms, float alt_min_cm, 
                         float alt_max_cm, float horiz_max_cm);

    /**
     * @brief Set combined position and velocity target
     * 
     * @details Commands vehicle to navigate to specified position with
     *          specified velocity profile for smooth trajectory execution
     *          with advanced motion control.
     * 
     * @param[in] destination Target position in NED coordinates (cm)
     * @param[in] velocity Target velocity in NED coordinates (cm/s)
     * @return true if command accepted, false if invalid parameters
     * 
     * @note Provides smooth trajectory control for advanced missions
     * @warning Velocity commands must be compatible with vehicle dynamics
     */
    bool guided_set_destination_posvel(const Vector3f& destination, const Vector3f& velocity);

    /**
     * @brief Set combined position and velocity target with yaw control
     * 
     * @details Extended position-velocity command with comprehensive yaw
     *          control options including absolute/relative angles and
     *          yaw rate specification for complex maneuvers.
     * 
     * @param[in] destination Target position in NED coordinates (cm)
     * @param[in] velocity Target velocity in NED coordinates (cm/s)
     * @param[in] use_yaw Enable yaw angle control
     * @param[in] yaw_cd Yaw angle in centidegrees
     * @param[in] use_yaw_rate Enable yaw rate control  
     * @param[in] yaw_rate_cds Yaw rate in centidegrees/second
     * @param[in] relative_yaw Yaw angle relative to current heading
     * @return true if command accepted, false if invalid parameters
     * 
     * @note Most comprehensive position control interface
     * @warning Complex parameter interactions require careful validation
     */
    bool guided_set_destination_posvel(const Vector3f& destination, const Vector3f& velocity,
                                     bool use_yaw, float yaw_cd, bool use_yaw_rate, 
                                     float yaw_rate_cds, bool relative_yaw);

    /**
     * @brief Set position target destination
     * 
     * @details Commands vehicle to navigate to specified position using
     *          waypoint navigation with default trajectory generation
     *          and automatic yaw control.
     * 
     * @param[in] destination Target position in NED coordinates (cm)
     * @return true if command accepted, false if invalid parameters
     * 
     * @note Simplest position control interface
     */
    bool guided_set_destination(const Vector3f& destination);

    /**
     * @brief Set position target from location
     * 
     * @details Commands vehicle to navigate to specified geographic location
     *          with automatic coordinate conversion and terrain adaptation.
     * 
     * @param[in] location Target location in global coordinates
     * @return true if command accepted, false if location invalid
     * 
     * @note Handles global coordinate conversion automatically
     */
    bool guided_set_destination(const Location& location);

    /**
     * @brief Set position target with yaw control
     * 
     * @details Commands vehicle to navigate to specified position with
     *          comprehensive yaw control options for precise positioning
     *          and orientation control.
     * 
     * @param[in] destination Target position in NED coordinates (cm)
     * @param[in] use_yaw Enable yaw angle control
     * @param[in] yaw_cd Yaw angle in centidegrees
     * @param[in] use_yaw_rate Enable yaw rate control
     * @param[in] yaw_rate_cds Yaw rate in centidegrees/second  
     * @param[in] relative_yaw Yaw angle relative to current heading
     * @return true if command accepted, false if invalid parameters
     * 
     * @note Enhanced position control with full yaw authority
     */
    bool guided_set_destination(const Vector3f& destination, bool use_yaw, float yaw_cd,
                               bool use_yaw_rate, float yaw_rate_cds, bool relative_yaw);

    /**
     * @brief Set velocity control target
     * 
     * @details Commands vehicle to maintain specified velocity vector
     *          without specific position target, enabling continuous
     *          motion control and dynamic path following.
     * 
     * @param[in] velocity Target velocity in NED coordinates (cm/s)
     * 
     * @note Continuous velocity control without position constraints
     * @warning Monitor vehicle position to prevent boundary violations
     */
    void guided_set_velocity(const Vector3f& velocity);

    /**
     * @brief Set velocity control target with yaw control
     * 
     * @details Commands vehicle to maintain specified velocity vector
     *          with comprehensive yaw control for complex trajectory
     *          following and dynamic maneuvering operations.
     * 
     * @param[in] velocity Target velocity in NED coordinates (cm/s)
     * @param[in] use_yaw Enable yaw angle control
     * @param[in] yaw_cd Yaw angle in centidegrees
     * @param[in] use_yaw_rate Enable yaw rate control
     * @param[in] yaw_rate_cds Yaw rate in centidegrees/second
     * @param[in] relative_yaw Yaw angle relative to current heading
     * 
     * @note Enhanced velocity control with full yaw authority
     */
    void guided_set_velocity(const Vector3f& velocity, bool use_yaw, float yaw_cd,
                            bool use_yaw_rate, float yaw_rate_cds, bool relative_yaw);

    /**
     * @brief Configure yaw control behavior
     * 
     * @details Sets comprehensive yaw control parameters for subsequent
     *          guided commands including angle/rate control and relative
     *          angle interpretation.
     * 
     * @param[in] use_yaw Enable yaw angle control
     * @param[in] yaw_cd Yaw angle in centidegrees
     * @param[in] use_yaw_rate Enable yaw rate control
     * @param[in] yaw_rate_cds Yaw rate in centidegrees/second
     * @param[in] relative_angle Yaw angle relative to current heading
     * 
     * @note Affects all subsequent guided commands until changed
     */
    void guided_set_yaw_state(bool use_yaw, float yaw_cd, bool use_yaw_rate,
                             float yaw_rate_cds, bool relative_angle);

    /**
     * @brief Get automatic heading for navigation
     * 
     * @details Calculates appropriate heading based on current navigation
     *          state and configured yaw behavior for autonomous navigation.
     * 
     * @return Calculated heading in degrees
     * 
     * @note Used by navigation system for automatic yaw control
     */
    float get_auto_heading();

    /**
     * @brief Clear all guided mode limits
     * 
     * @details Removes all operational limits including timeout, altitude,
     *          and horizontal distance constraints for unrestricted operation.
     * 
     * @warning Use with caution - removes safety boundaries
     */
    void guided_limit_clear();

    /**
     * @brief Set automatic yaw mode behavior
     * 
     * @details Configures automatic yaw control behavior for guided
     *          operations including waypoint facing, rate control,
     *          and manual override options.
     * 
     * @param[in] yaw_mode Desired automatic yaw mode
     * 
     * @note Affects yaw behavior during guided navigation
     */
    void set_auto_yaw_mode(autopilot_yaw_mode yaw_mode);

protected:
    const char *name() const override { return "GUIDED"; }
    const char *name4() const override { return "GUID"; }
    Mode::Number number() const override { return Mode::Number::GUIDED; }

    /**
     * @brief Get default automatic yaw mode
     * 
     * @details Determines appropriate automatic yaw mode based on
     *          configuration parameters and current operation type.
     * 
     * @param[in] rtl True if operation is return-to-launch
     * @return Appropriate automatic yaw mode
     * 
     * @note Different behavior for RTL vs normal guided operations
     */
    autopilot_yaw_mode get_default_auto_yaw_mode(bool rtl) const;

private:
    // Sub-mode execution methods
    void guided_pos_control_run();      ///< Execute position control sub-mode
    void guided_vel_control_run();      ///< Execute velocity control sub-mode  
    void guided_posvel_control_run();   ///< Execute position-velocity control sub-mode
    void guided_angle_control_run();    ///< Execute attitude control sub-mode
    void guided_takeoff_run();          ///< Execute takeoff sub-mode
    
    // Sub-mode initialization methods
    void guided_pos_control_start();    ///< Initialize position control sub-mode
    void guided_vel_control_start();    ///< Initialize velocity control sub-mode
    void guided_posvel_control_start(); ///< Initialize position-velocity control sub-mode
    void guided_angle_control_start();  ///< Initialize attitude control sub-mode
};
```

### Auto Mode

Auto mode provides autonomous mission execution using pre-programmed waypoint sequences with comprehensive navigation and mission management.

**Source:** `/ArduSub/mode.h:304-341`, `/ArduSub/mode_auto.cpp`

```cpp
/**
 * @brief Autonomous flight mode with mission execution
 * 
 * @details Provides fully autonomous operation using pre-programmed mission
 *          sequences. Executes waypoint navigation, circle patterns, loiter
 *          behaviors, and complex mission commands with automatic progression.
 * 
 * @note Inherits guided mode capabilities for enhanced mission flexibility
 * @warning Mission validation critical for safe autonomous operation
 */
class ModeAuto : public ModeGuided {
public:
    /**
     * @brief Initialize auto mode
     * 
     * @details Initializes autonomous mode by validating mission availability,
     *          configuring navigation systems, and starting mission execution.
     *          Performs comprehensive pre-flight checks for autonomous operation.
     * 
     * @param[in] ignore_checks Skip mission validation if true
     * @return true if mission loaded and ready, false on validation failure
     * 
     * @note Requires valid mission loaded in memory for initialization
     * @warning Mission validation prevents autonomous operation without waypoints
     */
    bool init(bool ignore_checks) override;

    /**
     * @brief Execute auto mode control loop
     * 
     * @details Executes current mission commands and manages mission progression.
     *          Handles waypoint navigation, circle patterns, loiter behaviors,
     *          and terrain recovery based on active sub-mode.
     * 
     * @note Mission update occurs every control loop iteration
     * @warning Mission command validation critical for safe execution
     */
    void run() override;
    
    bool requires_GPS() const override { return true; }
    bool requires_altitude() const override { return true; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return true; }

    /**
     * @brief Start loiter behavior
     * 
     * @details Initiates loiter behavior at current position with automatic
     *          position holding and configurable loiter parameters for
     *          station-keeping operations.
     * 
     * @return true if loiter started successfully, false on failure
     * 
     * @note Uses current position as loiter center point
     */
    bool auto_loiter_start();

    /**
     * @brief Start waypoint navigation to vector position
     * 
     * @details Initiates autonomous navigation to specified position using
     *          waypoint controller with automatic path planning and
     *          obstacle avoidance integration.
     * 
     * @param[in] destination Target position in NED coordinates (cm)
     * 
     * @note Position specified in local NED coordinate frame
     */
    void auto_wp_start(const Vector3f& destination);

    /**
     * @brief Start waypoint navigation to global location
     * 
     * @details Initiates autonomous navigation to specified global location
     *          with automatic coordinate conversion and terrain adaptation
     *          for geographic waypoint navigation.
     * 
     * @param[in] dest_loc Target location in global coordinates
     * 
     * @note Handles global coordinate conversion and terrain following
     * @warning Terrain data availability affects navigation accuracy
     */
    void auto_wp_start(const Location& dest_loc);

    /**
     * @brief Start circle pattern to edge position
     * 
     * @details Initiates circle pattern by first navigating to circle edge
     *          before beginning circular motion. Supports clockwise and
     *          counter-clockwise patterns with configurable radius.
     * 
     * @param[in] circle_center Center point of circle pattern
     * @param[in] radius_m Circle radius in meters
     * @param[in] ccw_turn True for counter-clockwise, false for clockwise
     * 
     * @note Vehicle navigates to circle edge before starting pattern
     * @warning Ensure adequate space for circle pattern execution
     */
    void auto_circle_movetoedge_start(const Location &circle_center, 
                                     float radius_m, bool ccw_turn);

    /**
     * @brief Start circle pattern execution
     * 
     * @details Begins circular flight pattern at current position using
     *          configured circle parameters including radius, speed,
     *          and direction for aerial survey or inspection operations.
     * 
     * @note Assumes vehicle is already positioned at circle starting point
     */
    void auto_circle_start();

    /**
     * @brief Start navigation guided sub-mode
     * 
     * @details Initiates navigation guided behavior allowing external
     *          guidance commands within autonomous mission context for
     *          dynamic mission modification and real-time path updates.
     * 
     * @note Enables external control within autonomous mission framework
     */
    void auto_nav_guided_start();

    /**
     * @brief Set region of interest for automatic yaw
     * 
     * @details Configures automatic yaw control to face specified location
     *          during autonomous flight for camera pointing, sensor
     *          orientation, or surveillance applications.
     * 
     * @param[in] roi_location Target location for automatic yaw pointing
     * 
     * @note Vehicle automatically faces ROI location during flight
     */
    void set_auto_yaw_roi(const Location &roi_location);

    /**
     * @brief Set automatic yaw to specific heading
     * 
     * @details Commands automatic yaw control to maintain specified heading
     *          with configurable turn rate and direction for precise
     *          orientation control during autonomous operations.
     * 
     * @param[in] angle_deg Target heading in degrees
     * @param[in] turn_rate_dps Turn rate in degrees per second
     * @param[in] direction Turn direction (-1=left, 0=shortest, 1=right)
     * @param[in] relative_angle Heading relative to current orientation
     * 
     * @note Provides precise heading control for autonomous operations
     */
    void set_auto_yaw_look_at_heading(float angle_deg, float turn_rate_dps, 
                                     int8_t direction, uint8_t relative_angle);

    /**
     * @brief Set yaw rate for continuous rotation
     * 
     * @details Commands continuous yaw rotation at specified rate for
     *          scanning operations, surveillance patterns, or dynamic
     *          orientation changes during autonomous flight.
     * 
     * @param[in] turn_rate_dps Yaw rate in degrees per second
     * 
     * @note Continuous rotation until new yaw command issued
     */
    void set_yaw_rate(float turn_rate_dps);

    /**
     * @brief Start terrain recovery procedure
     * 
     * @details Initiates terrain recovery behavior when vehicle loses
     *          terrain reference or encounters terrain following errors.
     *          Implements safe recovery to known good terrain reference.
     * 
     * @return true if terrain recovery started, false if not possible
     * 
     * @note Critical for safe terrain following operations
     * @warning Terrain recovery requires valid altitude reference
     */
    bool auto_terrain_recover_start();

protected:
    const char *name() const override { return "AUTO"; }
    const char *name4() const override { return "AUTO"; }
    Mode::Number number() const override { return Mode::Number::AUTO; }

private:
    // Auto sub-mode execution methods
    void auto_wp_run();            ///< Execute waypoint navigation
    void auto_circle_run();        ///< Execute circle pattern  
    void auto_nav_guided_run();    ///< Execute navigation guided mode
    void auto_loiter_run();        ///< Execute loiter behavior
    void auto_terrain_recover_run(); ///< Execute terrain recovery
};
```

## Sub-Mode Enumerations

### Guided Sub-Modes

```cpp
/**
 * @brief Guided mode sub-mode enumeration
 * 
 * @details Defines the different control types available in guided mode
 *          for flexible external control system integration.
 */
enum GuidedSubMode {
    Guided_WP,        ///< Waypoint/position control mode
    Guided_Velocity,  ///< Velocity vector control mode  
    Guided_PosVel,    ///< Combined position and velocity control mode
    Guided_Angle,     ///< Direct attitude control mode
};
```

### Auto Sub-Modes

```cpp
/**
 * @brief Auto mode sub-mode enumeration
 * 
 * @details Defines the different autonomous behaviors available in auto mode
 *          for comprehensive mission execution capabilities.
 */
enum AutoSubMode {
    Auto_WP,              ///< Waypoint navigation mode
    Auto_CircleMoveToEdge,///< Moving to circle edge before pattern start
    Auto_Circle,          ///< Circular flight pattern execution
    Auto_NavGuided,       ///< Navigation guided control mode
    Auto_Loiter,          ///< Position hold/loiter behavior  
    Auto_TerrainRecover   ///< Terrain reference recovery mode
};
```

### RTL State Enumeration

```cpp
/**
 * @brief Return-to-Launch state enumeration
 * 
 * @details Defines the sequential states in return-to-launch behavior
 *          for safe and predictable autonomous return operations.
 */
enum RTLState {
    RTL_InitialClimb,  ///< Initial climb to safe altitude
    RTL_ReturnHome,    ///< Navigation to home/launch position
    RTL_LoiterAtHome,  ///< Loiter behavior at home position
    RTL_FinalDescent,  ///< Controlled descent to surface
    RTL_Land           ///< Final landing/surface procedure
};
```

## Mode Transition State Machine

The mode transition system implements comprehensive validation and safety checking:

```mermaid
stateDiagram-v2
    [*] --> ValidateRequest: Mode Change Requested
    
    ValidateRequest --> CheckModeNumber: Validate Mode Enum
    CheckModeNumber --> ModeNotFound: Invalid Mode Number
    CheckModeNumber --> CheckGPS: Valid Mode Number
    
    CheckGPS --> GPSMissing: GPS Required but Unavailable
    CheckGPS --> CheckAltitude: GPS Requirements Met
    
    CheckAltitude --> AltitudeMissing: Altitude Required but Unavailable  
    CheckAltitude --> InitializeMode: Altitude Requirements Met
    
    InitializeMode --> InitializationFailed: Mode Init Returns False
    InitializeMode --> ModeTransition: Mode Init Successful
    
    ModeTransition --> ExitOldMode: Store Previous Mode
    ExitOldMode --> UpdateModeState: Cleanup Complete
    UpdateModeState --> NotifyGCS: Update Control Variables
    NotifyGCS --> ModeActive: Send Heartbeat & Notifications
    
    ModeNotFound --> [*]: Send Error Message
    GPSMissing --> [*]: Send GPS Error Message  
    AltitudeMissing --> [*]: Send Altitude Error Message
    InitializationFailed --> [*]: Send Init Error Message
    
    ModeActive --> ValidateRequest: New Mode Request
    ModeActive --> [*]: System Shutdown
    
    note right of CheckGPS
        GPS check validates:
        - Position lock available
        - HDOP within limits
        - Satellite count adequate
    end note
    
    note right of CheckAltitude
        Altitude check validates:
        - Barometer functioning
        - Depth sensor available
        - EKF altitude estimate valid
    end note
```

## Advanced Features

### Pilot Input Processing

The `get_pilot_desired_angle_rates()` method implements sophisticated pilot input processing with exponential curves, rate limiting, and trainer assistance:

```mermaid
flowchart TD
    A[Raw Pilot Inputs<br/>Roll, Pitch, Yaw] --> B[Apply Circular Limit<br/>ROLL_PITCH_INPUT_MAX]
    B --> C{Expo Enabled?<br/>g.acro_expo > 0}
    
    C -->|No| D[Linear Scaling<br/>rate = input * gain]
    C -->|Yes| E[Exponential Curve<br/>rate = expo*in³ + (1-expo)*in]
    
    D --> F[Calculate Yaw Rate<br/>yaw_rate = yaw_in * g.acro_yaw_p]
    E --> F
    
    F --> G{Acro Trainer Enabled?<br/>g.acro_trainer != DISABLED}
    
    G -->|No| H[Output Raw Rates]
    G -->|Yes| I[Calculate Earth Frame<br/>Leveling Rates]
    
    I --> J[Convert to Body Frame<br/>euler_rate_to_ang_vel()]
    J --> K{Trainer Mode?}
    
    K -->|LIMITED| L[Add Full Leveling<br/>rate += leveling_rate]
    K -->|LEVELING| M[Mix with Stick Input<br/>rate += leveling * mix_factor]
    
    L --> N[Apply Rate Limits<br/>Prevent Inverted Issues]
    M --> N
    
    N --> O[Final Rate Outputs<br/>Roll, Pitch, Yaw deg/s]
    
    style A fill:#e1f5fe
    style O fill:#e8f5e8
    style G fill:#fff3e0
    style K fill:#fff3e0
```

### Safety Critical Behaviors

**GPS Loss Response:**
```cpp
// GPS requirement validation in mode switching
if (new_flightmode->requires_GPS() && !sub.position_ok()) {
    gcs().send_text(MAV_SEVERITY_WARNING, 
                   "Mode change failed: %s requires position", 
                   new_flightmode->name());
    return false;
}
```

**Altitude Sensor Validation:**
```cpp
// Altitude requirement validation  
if (!flightmode->requires_altitude() &&
    new_flightmode->requires_altitude() &&
    !sub.control_check_barometer()) {
    gcs().send_text(MAV_SEVERITY_WARNING, 
                   "Mode change failed: %s need alt estimate", 
                   new_flightmode->name());
    return false;
}
```

## Integration Points

### Control System Integration

All flight modes integrate with ArduSub's core control systems through standardized interfaces:

- **Attitude Control:** `AC_AttitudeControl_Sub` for 6-DOF underwater vehicle attitude stabilization
- **Position Control:** `AC_PosControl` for 3D position maintenance and navigation  
- **Motor Control:** `AP_Motors6DOF` for comprehensive underwater vehicle motor mixing
- **Navigation:** `AC_WPNav` for waypoint navigation and path planning

### Parameter System Integration

Flight modes access configuration through the unified parameter system:

- **Main Parameters:** `Parameters &g` reference for core flight parameters
- **Secondary Parameters:** `ParametersG2 &g2` reference for extended parameters
- **Mode-Specific:** Each mode accesses relevant parameter groups for configuration

### Communication Integration

Mode status and telemetry integrate with ground control systems:

- **MAVLink Integration:** Mode numbers, names, and status transmitted via heartbeat messages
- **GCS Interface:** `GCS_Sub &gcs()` provides telemetry and command interfaces
- **Notification System:** `AP_Notify` integration for LED patterns and audio alerts

## Testing and Validation

### Mode Validation Testing

Each mode implementation includes comprehensive validation testing:

```cpp
// Example validation test structure
TEST(ModeTest, InitializationValidation) {
    // Test GPS requirements
    // Test altitude requirements  
    // Test initialization success/failure paths
    // Test mode transition validation
}

TEST(ModeTest, ControlLoopExecution) {
    // Test normal operation
    // Test disarmed behavior
    // Test pilot input processing
    // Test safety system integration
}
```

### Safety System Testing

Critical safety behaviors require extensive testing:

- **GPS Loss Simulation:** Validate mode restrictions when GPS unavailable
- **Altitude Sensor Failure:** Test mode behavior with invalid depth data
- **Communication Loss:** Verify failsafe activation and recovery procedures
- **Pilot Input Validation:** Test input limiting and safety bounds

## Configuration Parameters

### Mode-Specific Parameters

| Parameter | Description | Default | Range | Mode Impact |
|-----------|-------------|---------|-------|-------------|
| **ACRO_EXPO** | Acro mode exponential curve factor | 0.3 | 0.0-1.0 | Acro input feel |
| **ACRO_RP_P** | Acro roll/pitch rate gain | 4.5 | 1.0-10.0 | Acro responsiveness |
| **ACRO_YAW_P** | Acro yaw rate gain | 4.5 | 1.0-10.0 | Acro yaw rate |
| **ACRO_BAL_ROLL** | Acro trainer roll balance | 1.0 | 0.0-3.0 | Trainer leveling |
| **ACRO_BAL_PITCH** | Acro trainer pitch balance | 1.0 | 0.0-3.0 | Trainer leveling |
| **ACRO_TRAINER** | Acro trainer mode | 2 | 0-2 | Trainer behavior |
| **WP_YAW_BEHAVIOR** | Waypoint yaw behavior | 1 | 0-4 | Auto/Guided yaw |

### Safety Parameters

| Parameter | Description | Default | Range | Safety Impact |
|-----------|-------------|---------|-------|---------------|
| **ANGLE_MAX** | Maximum lean angle | 4500 | 1000-8000 | Attitude limits |
| **THR_FILT** | Throttle filter cutoff | 0.0 | 0.0-10.0 | Motor response |
| **GPS_HDOP_GOOD** | GPS HDOP threshold | 200 | 100-900 | GPS validation |
| **EKF_POSNE_M_NSE** | EKF position noise | 0.5 | 0.1-10.0 | Position accuracy |

## Performance Characteristics

### Real-Time Performance Requirements

| Operation | Target Time | Maximum Time | Frequency |
|-----------|-------------|--------------|-----------|
| **Mode Initialization** | <10ms | 50ms | On demand |
| **Control Loop Execution** | <10ms | 10ms | 100Hz |
| **Mode Transition** | <50ms | 100ms | On demand |
| **Safety Validation** | <5ms | 10ms | 100Hz |

### Memory Usage

| Component | RAM Usage | Flash Usage | Notes |
|-----------|-----------|-------------|-------|  
| **Mode Base Classes** | ~2KB | ~15KB | Virtual function tables |
| **Mode Instances** | ~8KB | ~45KB | All mode objects |
| **Navigation State** | ~4KB | - | Waypoint and guidance data |
| **Control Targets** | ~1KB | - | Attitude and position targets |

This comprehensive API reference provides complete documentation for the ArduSub flight mode system, enabling developers to understand, extend, and maintain the underwater vehicle control modes with full awareness of safety requirements, integration points, and operational characteristics.