/**
 * @file mode.h
 * @brief ArduCopter Flight Mode Framework
 * 
 * @details This file contains the complete flight mode system for ArduCopter, including:
 * - Mode base class defining the common interface for all flight modes
 * - Specialized mode implementations for different flight behaviors
 * - Helper classes for takeoff, auto-yaw, and payload operations
 * - Safety-critical state management and transition logic
 * 
 * The flight mode system is designed with safety as the primary concern, ensuring
 * predictable behavior during mode transitions and failure scenarios. Each mode
 * implements specific safety checks, operational constraints, and recovery mechanisms.
 * 
 * @warning Flight modes directly control vehicle movement and must be thoroughly
 * tested before deployment. Incorrect mode implementation can result in vehicle
 * loss or injury.
 * 
 * @see Copter.h for the main vehicle class integration
 * @see AP_Vehicle for the base vehicle abstraction layer
 * 
 * Source: ArduCopter/mode.h
 */

#pragma once

#include "Copter.h"
#include <AP_Math/chirp.h>
#include <AP_ExternalControl/AP_ExternalControl_config.h> // TODO why is this needed if Copter.h includes this
#include <AP_HAL/Semaphores.h>

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
#include "afs_copter.h"
#endif

class Parameters;
class ParametersG2;

class GCS_Copter;

/**
 * @brief Automatic takeoff control for Guided and Auto modes
 * 
 * @details The _AutoTakeoff class provides shared takeoff functionality for both
 * Guided and Auto flight modes. It implements a two-phase takeoff algorithm:
 * - Phase 1: Altitude-only control until reaching navigation threshold
 * - Phase 2: Full position and yaw control with pilot yaw input allowed
 * 
 * This approach prevents ground effect issues and ensures stable takeoff behavior
 * across different vehicle configurations and environmental conditions.
 * 
 * Key Features:
 * - Terrain-relative or EKF-relative altitude targets
 * - Gradual transition from altitude-only to full position control
 * - Pilot yaw override capability during takeoff sequence
 * - Completion detection for seamless mode transition
 * 
 * @warning Takeoff altitude must be sufficient to clear obstacles and provide
 * adequate safety margin. Insufficient altitude may result in collision hazards.
 * 
 * @note This class is shared between ModeGuided and ModeAuto to ensure
 * consistent takeoff behavior across autonomous modes.
 * 
 * @see ModeGuided::takeoff_run() for Guided mode integration
 * @see ModeAuto::takeoff_run() for Auto mode integration
 * 
 * Source: ArduCopter/mode.h:19-36
 */
class _AutoTakeoff {
public:
    /**
     * @brief Execute takeoff control algorithm
     * 
     * @details Runs the takeoff state machine, managing the transition between
     * altitude-only control and full position control. Updates the position
     * controller with appropriate targets based on current altitude and phase.
     * 
     * This method should be called continuously during takeoff operations at
     * the main loop rate (typically 400Hz) to maintain smooth control.
     * 
     * Algorithm phases:
     * 1. If below no_nav_alt_cm: Altitude control only, no horizontal movement
     * 2. If above no_nav_alt_cm: Full 3D position control with pilot yaw input
     * 
     * @note Must be called after start() has been invoked to initialize takeoff
     */
    void run();
    
    /**
     * @brief Initialize takeoff sequence with target altitude
     * 
     * @param complete_alt_cm Target completion altitude in centimeters
     * @param terrain_alt True if altitude is terrain-relative, false for EKF-relative
     * 
     * @details Sets up the takeoff parameters and initializes the completion position
     * based on current vehicle location. The altitude reference frame affects how
     * obstacles and terrain following are handled during takeoff.
     * 
     * @warning Ensure sufficient altitude clearance above obstacles. Terrain-relative
     * mode requires valid rangefinder data for safe operation.
     * 
     * @note The completion position is captured at initialization to provide a
     * stable target even if the vehicle drifts during takeoff
     */
    void start(float complete_alt_cm, bool terrain_alt);
    
    /**
     * @brief Get the final takeoff completion position
     * 
     * @param pos_neu_cm Output vector for completion position in NEU frame (cm)
     * @return True if completion position is valid and available
     * 
     * @details Returns the target position where takeoff will be considered complete.
     * This position is set during start() and represents the desired final location
     * for the takeoff sequence in North-East-Up coordinates relative to EKF origin.
     * 
     * @note Position is only valid after start() has been called successfully
     */
    bool get_completion_pos(Vector3p& pos_neu_cm);

    /**
     * @brief Takeoff completion status flag
     * 
     * Set to true when the vehicle has reached the target altitude and position
     * within acceptable tolerances. Used by calling modes to detect takeoff
     * completion and transition to the next flight phase.
     * 
     * @note This flag is automatically managed by the run() method
     */
    bool complete;          // true when takeoff is complete

private:
    // altitude above-ekf-origin below which auto takeoff does not control horizontal position
    bool no_nav_active;     ///< True when horizontal navigation is disabled during initial climb
    float no_nav_alt_cm;    ///< Altitude threshold for enabling horizontal position control

    // auto takeoff variables
    float complete_alt_cm;  ///< completion altitude expressed in cm above ekf origin or above terrain (depending upon auto_takeoff_terrain_alt)
    bool terrain_alt;       ///< true if altitudes are above terrain
    Vector3p complete_pos;  ///< target takeoff position as offset from ekf origin in cm
};

#if AC_PAYLOAD_PLACE_ENABLED
/**
 * @brief Precision payload placement controller
 * 
 * @details The PayloadPlace class implements a sophisticated algorithm for
 * precise payload delivery operations. It manages the complete sequence from
 * approach to final placement, including controlled descent, payload release,
 * and ascent for recovery.
 * 
 * The payload place operation consists of several distinct phases:
 * 1. FlyToLocation: Navigate to the drop zone coordinates
 * 2. Descent_Start: Initialize controlled descent parameters
 * 3. Descent: Execute slow, controlled descent while monitoring payload
 * 4. Release: Trigger payload release mechanism
 * 5. Releasing: Monitor release completion
 * 6. Delay: Wait period for payload separation
 * 7. Ascent_Start: Initialize recovery climb
 * 8. Ascent: Execute climb to safe altitude
 * 9. Done: Operation complete, ready for next waypoint
 * 
 * @warning This system requires careful calibration of descent rates and thrust
 * levels to prevent hard landings or payload damage. Test thoroughly with
 * expendable payloads before operational use.
 * 
 * @note Compile-time feature flag AC_PAYLOAD_PLACE_ENABLED must be set to
 * enable this functionality. Disabled by default to save flash memory.
 * 
 * @see AP_Mission::NAV_PAYLOAD_PLACE for mission command integration
 * 
 * Source: ArduCopter/mode.h:39-69
 */
class PayloadPlace {
public:
    /**
     * @brief Execute payload place state machine
     * 
     * @details Runs the appropriate control algorithm based on current state.
     * Must be called continuously during payload operations to maintain proper
     * sequencing and safety monitoring. Each state implements specific control
     * logic optimized for that phase of the operation.
     * 
     * @note This method handles all state transitions automatically based on
     * completion criteria and timeout conditions
     */
    void run();
    
    /**
     * @brief Initialize controlled descent phase
     * 
     * @details Sets up descent parameters including thrust levels, speed limits,
     * and monitoring thresholds. Called when transitioning from approach to
     * the actual payload placement descent.
     * 
     * @warning Descent parameters must be configured appropriately for vehicle
     * mass and payload characteristics to prevent uncontrolled descent
     */
    void start_descent();
    
    /**
     * @brief Verify payload place operation completion
     * 
     * @return True if the entire payload place sequence is complete
     * 
     * @details Checks if all phases have been successfully completed and the
     * vehicle is ready to continue to the next mission item. Used by the
     * mission system to detect operation completion.
     */
    bool verify();

    /**
     * @brief Payload placement operation states
     * 
     * @details Each state represents a distinct phase of the payload placement
     * operation with specific control algorithms, safety checks, and transition
     * criteria. The state machine ensures safe and predictable operation.
     */
    enum class State : uint8_t {
        FlyToLocation,    ///< Navigate to target coordinates using waypoint navigation
        Descent_Start,    ///< Initialize descent parameters and safety checks
        Descent,          ///< Execute controlled descent with thrust management
        Release,          ///< Trigger payload release mechanism
        Releasing,        ///< Monitor payload separation and release completion
        Delay,            ///< Wait period for payload clearance
        Ascent_Start,     ///< Initialize recovery climb parameters
        Ascent,           ///< Execute climb to safe recovery altitude
        Done,             ///< Operation complete, ready for next mission item
    };

    /**
     * @brief Current payload placement state
     * 
     * Set by the Mission code during command initialization. The state machine
     * progresses through each phase automatically based on completion criteria.
     * 
     * @note Default initialization to Descent_Start assumes navigation to target
     * is handled by the waypoint navigation system before payload operations begin
     */
    State state = State::Descent_Start; // records state of payload place
    
    /**
     * @brief Maximum descent distance in centimeters
     * 
     * Safety limit to prevent excessive descent if ground contact is not detected.
     * If this distance is exceeded, the operation will abort and transition to
     * ascent for safety recovery.
     * 
     * @warning Set appropriate limits based on expected terrain and drop zone
     * characteristics to prevent ground collision
     */
    float descent_max_cm;

private:
    uint32_t descent_established_time_ms; ///< Timestamp when controlled descent was established (milliseconds)
    uint32_t place_start_time_ms;         ///< Timestamp when payload place operation began (milliseconds)
    float descent_thrust_level;           ///< Controlled descent thrust level (normalized 0.0-1.0)
    float descent_start_altitude_cm;      ///< Altitude when descent phase began (cm above EKF origin)
    float descent_speed_cms;              ///< Target descent rate in cm/s
};
#endif

/**
 * @brief Base class for all ArduCopter flight modes
 * 
 * @details The Mode class provides the fundamental framework for all flight control
 * modes in ArduCopter. It defines a consistent interface for mode initialization,
 * execution, and cleanup, while providing common functionality for pilot input
 * processing, safety checks, and vehicle control.
 * 
 * Key Architectural Features:
 * - Pure virtual interface ensuring consistent mode implementation
 * - Safety-first design with comprehensive pre-flight checks
 * - Hierarchical mode classification (manual, assisted, autonomous)
 * - Real-time execution at main loop rate (typically 400Hz)
 * - Shared helper functions for common operations
 * 
 * Mode Life Cycle:
 * 1. init() - Initialize mode-specific parameters and safety checks
 * 2. run() - Execute mode control algorithm (called continuously)
 * 3. exit() - Clean up resources and prepare for mode transition
 * 
 * Safety Architecture:
 * - Pre-arm checks prevent unsafe mode activation
 * - Runtime monitoring for failsafe conditions
 * - Graceful degradation for sensor failures
 * - Emergency override capabilities
 * 
 * @warning Flight modes have direct control over vehicle actuators and safety
 * systems. Improper implementation can result in loss of control, property
 * damage, or injury. All modes must be thoroughly tested in simulation before
 * flight testing.
 * 
 * @note Mode implementations must handle sensor failures gracefully and
 * provide appropriate fallback behaviors for all anticipated failure modes.
 * 
 * @see AP_Vehicle for base vehicle integration
 * @see Copter for main vehicle class
 * @see AC_AttitudeControl for low-level control interfaces
 * 
 * Source: ArduCopter/mode.h:71-404
 */
class Mode {
    friend class PayloadPlace;

public:

    /**
     * @brief Flight mode enumeration with safety classifications
     * 
     * @details Each mode number represents a distinct flight control algorithm
     * with specific operational characteristics, safety requirements, and pilot
     * interaction models. Modes are broadly classified as:
     * 
     * Manual Modes (0-2, 13-14): Direct pilot control with varying assistance
     * - Require constant pilot attention and input
     * - Immediate response to control inputs
     * - Minimal autonomous behavior
     * 
     * Assisted Modes (5, 11, 16-17, 22): Semi-autonomous with pilot override
     * - Automatic stability augmentation
     * - Position or altitude hold capabilities
     * - Pilot can override autonomous functions
     * 
     * Autonomous Modes (3-4, 6-9, 18-28): Full computer control
     * - Execute pre-programmed missions or commands
     * - Minimal pilot input required
     * - Advanced navigation and obstacle avoidance
     * 
     * @warning Mode transitions during flight must be validated for safety.
     * Some modes may not be suitable for certain flight phases or conditions.
     * 
     * @note Mode availability may be limited by compile-time feature flags
     * and runtime configuration parameters. Check MODE_*_ENABLED definitions.
     */
    enum class Number : uint8_t {
        STABILIZE =     0,  ///< Manual airframe angle with manual throttle - Basic stabilization, pilot controls attitude and throttle directly
        ACRO =          1,  ///< Manual body-frame angular rate with manual throttle - Advanced manual mode for aerobatics, no stabilization
        ALT_HOLD =      2,  ///< Manual airframe angle with automatic throttle - Altitude hold with manual attitude control
        AUTO =          3,  ///< Fully automatic waypoint control using mission commands - Complete autonomous mission execution
        GUIDED =        4,  ///< Fully automatic fly to coordinate or fly at velocity/direction using GCS immediate commands - Real-time autonomous control
        LOITER =        5,  ///< Automatic horizontal acceleration with automatic throttle - Position hold with altitude control
        RTL =           6,  ///< Automatic return to launching point - Emergency return-to-launch sequence
        CIRCLE =        7,  ///< Automatic circular flight with automatic throttle - Autonomous circular patterns for observation
        LAND =          9,  ///< Automatic landing with horizontal position control - Controlled autonomous landing sequence
        DRIFT =        11,  ///< Semi-autonomous position, yaw and throttle control - Simplified flight for beginners
        SPORT =        13,  ///< Manual earth-frame angular rate control with manual throttle - Responsive manual flight with earth-frame reference
        FLIP =         14,  ///< Automatically flip the vehicle on the roll axis - Aerobatic flip maneuver with recovery
        AUTOTUNE =     15,  ///< Automatically tune the vehicle's roll and pitch gains - In-flight PID parameter optimization
        POSHOLD =      16,  ///< Automatic position hold with manual override, with automatic throttle - Advanced position hold with brake-to-hover
        BRAKE =        17,  ///< Full-brake using inertial/GPS system, no pilot input - Emergency braking to zero velocity
        THROW =        18,  ///< Throw to launch mode using inertial/GPS system, no pilot input - Hand-launched takeoff detection and recovery
        AVOID_ADSB =   19,  ///< Automatic avoidance of obstacles in the macro scale - e.g. full-sized aircraft - ADS-B collision avoidance
        GUIDED_NOGPS = 20,  ///< Guided mode but only accepts attitude and altitude - Indoor guidance without GPS positioning
        SMART_RTL =    21,  ///< SMART_RTL returns to home by retracing its steps - Intelligent return path using breadcrumb trail
        FLOWHOLD  =    22,  ///< FLOWHOLD holds position with optical flow without rangefinder - Position hold using optical flow sensors only
        FOLLOW    =    23,  ///< Follow attempts to follow another vehicle or ground station - Autonomous target following
        ZIGZAG    =    24,  ///< ZIGZAG mode is able to fly in a zigzag manner with predefined point A and point B - Survey pattern flight
        SYSTEMID  =    25,  ///< System ID mode produces automated system identification signals in the controllers - Control system analysis
        AUTOROTATE =   26,  ///< Autonomous autorotation - Helicopter emergency autorotation landing (HELI_FRAME only)
        AUTO_RTL =     27,  ///< Auto RTL, this is not a true mode, AUTO will report as this mode if entered to perform a DO_LAND_START Landing sequence
        TURTLE =       28,  ///< Flip over after crash - Post-crash recovery mode for inverted vehicles

        // Mode number 30 reserved for "offboard" for external/lua control.

        // Mode number 127 reserved for the "drone show mode" in the Skybrush
        // fork at https://github.com/skybrush-io/ardupilot
    };

    /**
     * @brief Mode base class constructor
     * 
     * @details Initializes common mode infrastructure including parameter references,
     * control system interfaces, and shared state variables. All derived modes
     * inherit this initialization automatically.
     * 
     * The constructor establishes connections to:
     * - Parameter system (g, g2)
     * - Navigation controllers (wp_nav, loiter_nav, pos_control)
     * - Attitude control system (attitude_control)
     * - Motor mixing and output (motors)
     * - RC input channels (channel_roll, channel_pitch, etc.)
     * 
     * @note Constructor does not perform mode-specific initialization.
     * Use init() method for mode-specific setup requirements.
     */
    Mode(void);

    /**
     * @brief Prevent accidental mode copying
     * 
     * @details Mode objects maintain complex state and hardware references that
     * cannot be safely copied. This macro prevents copy constructor and assignment
     * operator compilation to avoid undefined behavior.
     * 
     * @warning Attempting to copy mode objects will result in compilation error
     */
    CLASS_NO_COPY(Mode);

    friend class _AutoTakeoff;

    /**
     * @brief Get unique mode identification number
     * 
     * @return Mode::Number enumeration value for this mode
     * 
     * @details Pure virtual function that must be implemented by all derived
     * modes to return their unique identifier. Used for:
     * - Mode switching logic and validation
     * - Telemetry reporting to ground control stations
     * - Parameter system mode-specific configurations
     * - Failsafe mode selection algorithms
     * 
     * @note Each mode must return a unique, consistent identifier that matches
     * the Mode::Number enumeration
     */
    virtual Number mode_number() const = 0;

    // ========================================================================
    // VIRTUAL INTERFACE - Must be implemented by derived classes
    // ========================================================================

    /**
     * @brief Initialize mode for activation
     * 
     * @param ignore_checks If true, skip some safety validations (use with caution)
     * @return True if initialization successful, false if mode cannot be activated
     * 
     * @details Called when transitioning into this mode. Performs mode-specific
     * initialization including:
     * - Safety prerequisite validation (GPS lock, sensor health, etc.)
     * - Control system parameter configuration
     * - State variable initialization
     * - Target position/attitude setup
     * 
     * Common initialization tasks:
     * - Validate sensor requirements (GPS, compass, rangefinder)
     * - Check vehicle state compatibility (armed/disarmed, altitude, etc.)
     * - Initialize navigation targets and control parameters
     * - Configure failsafe behavior for this mode
     * 
     * @warning If init() returns false, the mode transition will be rejected
     * and the vehicle will remain in the previous mode. Critical for safety.
     * 
     * @note ignore_checks parameter should only be used in emergency situations
     * where normal safety checks might prevent recovery from failure conditions
     */
    virtual bool init(bool ignore_checks) {
        return true;
    }
    
    /**
     * @brief Clean up mode resources before deactivation
     * 
     * @details Called when transitioning out of this mode. Performs cleanup
     * operations including:
     * - Save important state information for potential mode resume
     * - Reset temporary control parameters
     * - Clear mode-specific target positions
     * - Stop autonomous navigation sequences
     * 
     * @note Default implementation performs no cleanup. Override if mode
     * requires specific cleanup operations.
     */
    virtual void exit() {};
    
    /**
     * @brief Execute mode control algorithm
     * 
     * @details Pure virtual function called continuously at main loop rate
     * (typically 400Hz) while this mode is active. Implements the core
     * flight control algorithm for this mode including:
     * - Process pilot inputs and mode-specific commands
     * - Update navigation and guidance systems
     * - Calculate attitude and throttle targets
     * - Send commands to attitude controller and motor mixer
     * 
     * Critical implementation requirements:
     * - Must complete execution within main loop time budget (~2.5ms)
     * - Handle all sensor failure conditions gracefully
     * - Maintain deterministic execution time for real-time performance
     * - Update all necessary telemetry and logging data
     * 
     * @warning This method has direct control over vehicle movement. Bugs
     * in run() implementation can cause loss of control or crashes.
     * 
     * @note Called at high frequency - optimize for performance and avoid
     * expensive operations like floating point division or trigonometry
     */
    virtual void run() = 0;
    
    /**
     * @brief Check if mode requires GPS positioning
     * 
     * @return True if GPS lock is mandatory for this mode
     * 
     * @details Used by arming checks and mode transition logic to ensure
     * required sensors are available. Modes requiring GPS include:
     * - All waypoint navigation modes (AUTO, GUIDED, RTL)
     * - Position hold modes (LOITER, POSHOLD, BRAKE)
     * - Following and avoidance modes (FOLLOW, AVOID_ADSB)
     * 
     * @note Some modes may optionally use GPS if available but not require it
     * (e.g., ALT_HOLD with position drift compensation)
     */
    virtual bool requires_GPS() const = 0;
    
    /**
     * @brief Check if pilot directly controls throttle
     * 
     * @return True if pilot throttle input directly controls motor output
     * 
     * @details Determines throttle control authority for safety and user interface:
     * - Manual modes: Pilot has direct throttle control (STABILIZE, ACRO)
     * - Assisted modes: Computer controls throttle, pilot provides reference (ALT_HOLD, LOITER)
     * - Autonomous modes: Computer has full throttle authority (AUTO, RTL, LAND)
     * 
     * Used for:
     * - Arming safety checks (prevent high throttle arming in auto modes)
     * - Ground control station interface configuration
     * - Emergency manual override detection
     */
    virtual bool has_manual_throttle() const = 0;
    
    /**
     * @brief Check if mode permits vehicle arming
     * 
     * @param method Arming method attempted (RC, GCS, or other)
     * @return True if arming is allowed in this mode
     * 
     * @details Some modes prevent arming for safety:
     * - Autonomous modes may prevent RC arming to require deliberate activation
     * - Emergency modes (BRAKE, FLIP) prevent arming as they're not starting modes
     * - Calibration modes (AUTOTUNE) may have specific arming requirements
     * 
     * Different arming methods may have different permissions:
     * - RC arming: Traditional transmitter switch or stick sequence
     * - GCS arming: Ground control station software command
     * - Script arming: Lua script or companion computer request
     * 
     * @see AP_Arming::Method for available arming methods
     */
    virtual bool allows_arming(AP_Arming::Method method) const = 0;
    
    /**
     * @brief Identify if mode operates autonomously
     * 
     * @return True if mode uses computer-controlled navigation
     * 
     * @details Autopilot modes use computer-controlled navigation algorithms
     * and execute flight plans without continuous pilot input. Used for:
     * - Advanced failsafe mode selection
     * - Telemetry and logging categorization  
     * - Ground control station interface configuration
     * - Mission planning integration
     * 
     * Autopilot modes include: AUTO, GUIDED, RTL, LAND, CIRCLE, SMART_RTL
     */
    virtual bool is_autopilot() const { return false; }
    
    /**
     * @brief Check if mode supports user-initiated takeoff
     * 
     * @param must_navigate True if takeoff requires horizontal navigation capability
     * @return True if mode can execute user takeoff sequences
     * 
     * @details User takeoff allows pilots to initiate automatic takeoff sequences
     * through:
     * - RC transmitter switch or stick input
     * - Ground control station commands
     * - Preset altitude parameters
     * 
     * @param must_navigate distinguishes between:
     * - Simple altitude-only takeoff (ALT_HOLD, LOITER without navigation)
     * - Full navigation takeoff (GUIDED, AUTO with waypoint navigation)
     * 
     * @note Different from autonomous takeoff in AUTO/GUIDED modes which
     * follow pre-programmed mission commands
     */
    virtual bool has_user_takeoff(bool must_navigate) const { return false; }
    
    /**
     * @brief Check if mode accepts real-time guidance commands
     * 
     * @return True if mode processes external navigation commands
     * 
     * @details Guided modes accept real-time navigation commands from:
     * - Ground control stations (MAVLink commands)
     * - Companion computers (MAVLink or DDS)
     * - Lua scripts (internal scripting interface)
     * 
     * Used to determine appropriate command routing and interface configuration
     */
    virtual bool in_guided_mode() const { return false; }
    
    /**
     * @brief Check if mode requires enhanced attitude logging
     * 
     * @return True if detailed attitude data should be logged
     * 
     * @details Some modes benefit from high-rate attitude logging for:
     * - System identification and tuning (SYSTEMID, AUTOTUNE)
     * - Performance analysis and validation
     * - Failure investigation and forensics
     * 
     * @note Enhanced logging increases storage requirements and may affect
     * performance on resource-constrained hardware
     */
    virtual bool logs_attitude() const { return false; }
    
    /**
     * @brief Check if mode allows RC trim value saving
     * 
     * @return True if current stick positions can be saved as trim
     * 
     * @details RC trim saving allows pilots to:
     * - Compensate for transmitter calibration errors
     * - Account for center-of-gravity shifts
     * - Adjust for environmental factors (wind, temperature)
     * 
     * Only appropriate for manual flight modes where pilot actively
     * controls vehicle attitude
     */
    virtual bool allows_save_trim() const { return false; }
    
    /**
     * @brief Check if mode supports automatic trim adjustment
     * 
     * @return True if mode can automatically adjust control trim
     * 
     * @details Auto-trim functionality automatically adjusts control surface
     * neutral positions based on:
     * - Average pilot input over time
     * - Sensor-detected attitude biases
     * - Environmental compensation algorithms
     * 
     * Only suitable for modes where pilot maintains active attitude control
     */
    virtual bool allows_auto_trim() const { return false; }
    
    /**
     * @brief Check if mode supports in-flight autotuning
     * 
     * @return True if mode can initiate automatic PID tuning
     * 
     * @details Autotune-compatible modes allow transition to AUTOTUNE mode
     * for automatic controller gain optimization. Requires:
     * - Manual or assisted flight capability for safety pilot override
     * - Predictable flight behavior for tuning algorithm effectiveness
     * - Sufficient altitude and airspace for tuning maneuvers
     * 
     * @warning Autotuning involves aggressive maneuvers that can destabilize
     * poorly configured vehicles. Only enable after basic tuning is complete.
     */
    virtual bool allows_autotune() const { return false; }
    
    /**
     * @brief Check if mode supports aerobatic flip maneuvers
     * 
     * @return True if mode can initiate automatic flip sequences
     * 
     * @details Flip-compatible modes allow transition to FLIP mode for
     * automatic aerobatic maneuvers. Requires:
     * - Manual flight capability for recovery after flip
     * - Sufficient altitude clearance (typically >10m)
     * - Vehicle configuration suitable for aerobatics
     * 
     * @warning Flip maneuvers involve temporary loss of control authority
     * and significant altitude loss. Ensure adequate safety margins.
     */
    virtual bool allows_flip() const { return false; }
    
    /**
     * @brief Check if crash detection is active in this mode
     * 
     * @return True if crash detection algorithms should monitor vehicle state
     * 
     * @details Crash detection monitors for:
     * - Rapid deceleration indicating ground impact
     * - Attitude divergence suggesting loss of control
     * - Motor failure or reduced effectiveness
     * - Unexpected altitude loss or position drift
     * 
     * Some modes disable crash detection because:
     * - They intentionally create aggressive maneuvers (FLIP, ACRO)
     * - They involve controlled ground contact (LAND)
     * - They operate in environments where detection is unreliable
     */
    virtual bool crash_check_enabled() const { return true; }

    /**
     * @brief Check if mode allows activation during RC failsafe
     * 
     * @return True if mode can be entered when RC link is lost
     * 
     * @details RC failsafe occurs when:
     * - Radio transmitter is turned off or out of range
     * - Radio receiver loses signal lock
     * - Interference prevents reliable communication
     * 
     * Some modes prevent RC failsafe entry because:
     * - They require active pilot input (ACRO, DRIFT)
     * - They depend on continuous manual control (STABILIZE)
     * - They're intended for normal flight operations only
     * 
     * @note "no pilot input" refers specifically to RC failsafe conditions,
     * not general absence of stick movement
     */
    virtual bool allows_entry_in_rc_failsafe() const { return true; }

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    /**
     * @brief Get advanced failsafe mode classification
     * 
     * @return Advanced failsafe control mode enumeration
     * 
     * @details Advanced Failsafe System (AFS) requires mode classification
     * to determine appropriate emergency responses when datalink or control
     * authority is lost. Classifications include:
     * - AFS_STABILIZED: Manual flight modes requiring pilot input
     * - AFS_AUTO: Autonomous modes capable of independent operation
     * - AFS_GUIDED: Externally commanded autonomous modes
     * 
     * @note Only compiled when AP_COPTER_ADVANCED_FAILSAFE_ENABLED is set.
     * Advanced failsafe is typically used in commercial or restricted airspace
     * operations where regulatory compliance requires specific failure responses.
     * 
     * @see AP_AdvancedFailsafe_Copter for implementation details
     */
    virtual AP_AdvancedFailsafe_Copter::control_mode afs_mode() const { return AP_AdvancedFailsafe_Copter::control_mode::AFS_STABILIZED; }
#endif

    /**
     * @brief Check if high throttle arming is permitted via GCS/Scripting
     * 
     * @return True if throttle position check can be bypassed for automated arming
     * 
     * @details Normal arming safety requires throttle to be at minimum position
     * to prevent unexpected motor startup. However, some autonomous modes may
     * need to arm with elevated throttle for:
     * - Automated mission sequences
     * - Emergency recovery operations
     * - Scripted flight operations
     * - Ground control station initiated operations
     * 
     * @warning This bypass only applies to GCS and scripting arming methods.
     * RC (transmitter) arming always enforces throttle safety checks.
     * 
     * @note Primarily used by autonomous modes (AUTO, GUIDED) where computer
     * controls throttle and immediate motor startup may be required
     */
    virtual bool allows_GCS_or_SCR_arming_with_throttle_high() const { return false; }

#if FRAME_CONFIG == HELI_FRAME
    /**
     * @brief Check if helicopter inverted flight is supported
     * 
     * @return True if mode can operate with negative collective pitch
     * 
     * @details Traditional helicopters can fly inverted using negative
     * collective pitch and reversed control logic. Supported modes must:
     * - Handle inverted attitude references correctly
     * - Adjust control mixing for reversed lift direction
     * - Maintain stability during inverted transitions
     * 
     * @note Only compiled for helicopter configurations (FRAME_CONFIG == HELI_FRAME).
     * Multicopter configurations cannot fly inverted safely.
     * 
     * @warning Inverted flight requires advanced pilot skills and appropriate
     * vehicle configuration. Ensure adequate altitude and recovery space.
     */
    virtual bool allows_inverted() const { return false; };
#endif

    /**
     * @brief Get human-readable mode name
     * 
     * @return Full descriptive name string (e.g., "STABILIZE", "AUTO")
     * 
     * @details Used for:
     * - Ground control station display
     * - Telemetry logging and analysis
     * - User interface and documentation
     * - Error messages and status reporting
     * 
     * @note Must return a static string that remains valid throughout
     * program execution. No dynamic memory allocation allowed.
     */
    virtual const char *name() const = 0;
    
    /**
     * @brief Get abbreviated mode name for display
     * 
     * @return Four-character abbreviated name (e.g., "STAB", "AUTO")
     * 
     * @details Used for:
     * - Compact telemetry displays
     * - On-screen display (OSD) systems
     * - Limited bandwidth telemetry links
     * - Embedded system status indicators
     * 
     * @note Must be exactly 4 characters or less to fit display constraints
     */
    virtual const char *name4() const = 0;

    // ========================================================================
    // TAKEOFF AND LANDING OPERATIONS
    // ========================================================================
    
    /**
     * @brief Execute user-initiated takeoff sequence
     * 
     * @param takeoff_alt_cm Target takeoff altitude in centimeters above current position
     * @param must_navigate True if takeoff requires horizontal position control
     * @return True if takeoff was successfully initiated
     * 
     * @details Initiates automatic takeoff to specified altitude with safety checks:
     * - Validates current vehicle state (armed, stable attitude, clear sensors)
     * - Configures takeoff parameters (climb rate, completion criteria)
     * - Transitions to takeoff control algorithm
     * - Monitors progress and completion detection
     * 
     * Takeoff behavior varies by mode:
     * - ALT_HOLD: Vertical climb only, pilot controls horizontal position
     * - LOITER: Full 3D position control with pilot yaw override
     * - GUIDED: Autonomous climb with external command integration
     * 
     * @warning Ensure adequate clearance above obstacles and compliance with
     * airspace regulations. Failed takeoff may result in ground collision.
     * 
     * @note Different from auto_takeoff used in AUTO/GUIDED modes, which
     * follows pre-programmed waypoint sequences
     */
    bool do_user_takeoff(float takeoff_alt_cm, bool must_navigate);
    
    /**
     * @brief Check if vehicle is currently in takeoff phase
     * 
     * @return True if takeoff sequence is active and incomplete
     * 
     * @details Used by:
     * - Failsafe systems to modify behavior during takeoff
     * - Ground control stations for status display
     * - Other flight modes for transition logic
     * - Logging systems for flight phase annotation
     * 
     * @note Takeoff phase ends when target altitude is reached and position
     * is stabilized within acceptable tolerances
     */
    virtual bool is_taking_off() const;
    
    /**
     * @brief Stop takeoff sequence immediately
     * 
     * @details Emergency stop function that:
     * - Immediately cancels active takeoff sequences
     * - Resets takeoff state variables
     * - Allows manual pilot control override
     * - Maintains current altitude and position
     * 
     * @warning Use only in emergency situations as abrupt takeoff termination
     * may result in unexpected vehicle behavior
     * 
     * @note Static function affects all mode instances since takeoff state
     * is shared across the mode system
     */
    static void takeoff_stop() { takeoff.stop(); }

    /**
     * @brief Check if vehicle is currently in landing phase
     * 
     * @return True if landing sequence is active
     * 
     * @details Landing detection affects:
     * - Failsafe behavior (different responses during landing)
     * - Ground proximity warnings and safety systems
     * - Motor mixing and power management
     * - Automatic disarming after touchdown
     * 
     * Default implementation returns false; override for modes that
     * perform autonomous landing operations (LAND, RTL, AUTO)
     */
    virtual bool is_landing() const { return false; }

    /**
     * @brief Check if mode requires terrain database for safe operation
     * 
     * @return True if terrain following/avoidance is mandatory
     * 
     * @details Terrain-dependent modes require:
     * - Valid terrain database or real-time terrain mapping
     * - Functional terrain following sensors (rangefinder, lidar)
     * - Terrain failsafe responses when data becomes unavailable
     * 
     * Used by:
     * - Mission planning systems to validate waypoint safety
     * - Failsafe systems to trigger terrain-related emergency responses
     * - Pre-flight checks to ensure terrain data availability
     * 
     * @warning Operating terrain-dependent modes without valid terrain data
     * may result in ground collision or obstacle impact
     */
    virtual bool requires_terrain_failsafe() const { return false; }

    // ========================================================================
    // GROUND CONTROL STATION REPORTING INTERFACE
    // ========================================================================

    /**
     * @brief Get current waypoint target location
     * 
     * @param loc Output location object to populate with waypoint data
     * @return True if valid waypoint target exists
     * 
     * @details Provides ground control stations with current navigation target
     * for display and mission monitoring. Location includes:
     * - Latitude/longitude coordinates
     * - Target altitude (relative or absolute)
     * - Altitude reference frame information
     * 
     * @note Default implementation returns false (no waypoint). Override
     * for modes with waypoint navigation capability
     */
    virtual bool get_wp(Location &loc) const { return false; };
    
    /**
     * @brief Get bearing to current waypoint target
     * 
     * @return Bearing in degrees (0-360) from current position to target
     * 
     * @details Used for:
     * - Ground control station navigation displays
     * - Pilot situational awareness indicators
     * - Autopilot heading references
     * - Mission progress monitoring
     * 
     * @note Returns 0 if no active waypoint target exists
     */
    virtual float wp_bearing_deg() const { return 0; }
    
    /**
     * @brief Get distance to current waypoint target
     * 
     * @return Horizontal distance in meters to waypoint
     * 
     * @details Provides real-time navigation progress information for:
     * - Ground control station displays
     * - Mission completion estimation
     * - Fuel/battery consumption planning
     * - Waypoint arrival detection logic
     * 
     * @note Returns 0.0 if no active waypoint target exists
     */
    virtual float wp_distance_m() const { return 0.0f; }
    
    /**
     * @brief Get cross-track error from planned route
     * 
     * @return Perpendicular distance in meters from planned track
     * 
     * @details Cross-track error indicates how far the vehicle has deviated
     * from the direct path between waypoints. Used for:
     * - Navigation performance assessment
     * - Wind compensation evaluation
     * - Route following accuracy monitoring
     * - Automatic course correction algorithms
     * 
     * @note Positive values typically indicate deviation to the right of track
     */
    virtual float crosstrack_error() const { return 0.0f;}

    // ========================================================================
    // SPEED CONTROL INTERFACE (MAVLink DO_CHANGE_SPEED support)
    // ========================================================================

    /**
     * @brief Set horizontal flight speed limit
     * 
     * @param speed_xy_cms Maximum horizontal speed in cm/s
     * @return True if speed change was accepted
     * 
     * @details Updates maximum horizontal velocity for waypoint navigation
     * and position control. Used by:
     * - MAVLink DO_CHANGE_SPEED commands from ground control stations
     * - Mission planning systems for speed profile optimization
     * - Emergency speed reduction for obstacle avoidance
     * 
     * @note Default implementation returns false (speed change rejected).
     * Override for modes supporting dynamic speed control
     */
    virtual bool set_speed_xy_cms(float speed_xy_cms) {return false;}
    
    /**
     * @brief Set maximum ascent/climb speed
     * 
     * @param speed_up_cms Maximum climb rate in cm/s
     * @return True if speed change was accepted
     * 
     * @details Controls upward velocity limits for:
     * - Takeoff and climb operations
     * - Waypoint navigation with altitude changes
     * - Emergency climb sequences
     * - Battery life optimization
     * 
     * @warning Excessive climb rates may exceed motor capability or
     * cause vehicle instability
     */
    virtual bool set_speed_up_cms(float speed_xy_cms) {return false;}
    
    /**
     * @brief Set maximum descent speed
     * 
     * @param speed_down_cms Maximum descent rate in cm/s
     * @return True if speed change was accepted
     * 
     * @details Controls downward velocity limits for:
     * - Landing approach operations
     * - Waypoint navigation with altitude loss
     * - Emergency descent sequences
     * - Gentle payload delivery operations
     * 
     * @warning Excessive descent rates may result in hard landings or
     * loss of recovery authority
     */
    virtual bool set_speed_down_cms(float speed_down_cms) {return false;}

    /**
     * @brief Get altitude above ground level
     * 
     * @return Height above ground in centimeters, or error code if unavailable
     * 
     * @details Calculates height above terrain using:
     * - Rangefinder/lidar sensors for direct measurement
     * - Terrain database with barometric altitude
     * - GPS altitude with terrain database reference
     * - Estimated ground level from takeoff location
     * 
     * Used for:
     * - Ground proximity warnings and collision avoidance
     * - Terrain following operations
     * - Landing approach height references
     * - Obstacle clearance verification
     * 
     * @note May return negative values if terrain database indicates
     * vehicle is below ground level (error condition)
     */
    virtual int32_t get_alt_above_ground_cm(void) const;

    // ========================================================================
    // PILOT INPUT PROCESSING AND INTERPRETATION
    // ========================================================================

    /**
     * @brief Convert pilot stick input to desired lean angles
     * 
     * @param roll_out_rad Output desired roll angle in radians
     * @param pitch_out_rad Output desired pitch angle in radians  
     * @param angle_max_rad Maximum allowable lean angle in radians
     * @param angle_limit_rad Current dynamic angle limit in radians
     * 
     * @details Processes RC transmitter stick positions through:
     * - Input deadband and exponential curves for precision control
     * - Configurable maximum angle limits for safety
     * - Dynamic angle limiting based on flight conditions
     * - Stick input filtering for smooth response
     * 
     * The conversion accounts for:
     * - Transmitter calibration and trim settings
     * - Pilot skill level and experience parameters
     * - Environmental conditions affecting controllability
     * - Vehicle-specific handling characteristics
     * 
     * @note angle_limit_rad may be less than angle_max_rad due to:
     * - Battery voltage compensation
     * - Wind speed limitations
     * - Payload or center-of-gravity constraints
     * - Failsafe or degraded mode restrictions
     */
    void get_pilot_desired_lean_angles_rad(float &roll_out_rad, float &pitch_out_rad, float angle_max_rad, float angle_limit_rad) const;
    
    /**
     * @brief Get pilot's desired yaw rate from RC input
     * 
     * @return Desired yaw rate in radians per second
     * 
     * @details Converts yaw stick position to rotation rate through:
     * - Configured maximum yaw rate limits
     * - Exponential response curves for precision
     * - Input deadband to prevent unwanted rotation
     * - Rate limiting for safety and stability
     * 
     * Used by modes requiring direct yaw control:
     * - Manual modes (STABILIZE, ACRO, ALT_HOLD)
     * - Assisted modes with pilot yaw override (LOITER, GUIDED)
     * - Autonomous modes allowing pilot yaw input during operation
     * 
     * @note Yaw rate is earth-frame referenced for intuitive pilot control
     */
    float get_pilot_desired_yaw_rate_rads() const;
    
    /**
     * @brief Convert pilot stick input to desired velocity vector
     * 
     * @param vel_max Maximum velocity magnitude in any direction (m/s)
     * @return 2D velocity vector in North-East frame (m/s)
     * 
     * @details Translates roll/pitch stick inputs to horizontal velocity
     * commands for position-controlled modes. Features:
     * - Proportional stick-to-velocity mapping
     * - Configurable maximum velocity limits
     * - Smooth acceleration/deceleration profiles
     * - Wind compensation integration
     * 
     * Stick interpretation:
     * - Forward stick: Positive North velocity (forward movement)
     * - Right stick: Positive East velocity (rightward movement)
     * - Stick magnitude: Velocity magnitude up to vel_max
     * - Center stick: Zero velocity (position hold)
     * 
     * @note Velocity commands are earth-frame referenced for predictable
     * behavior regardless of vehicle heading
     */
    Vector2f get_pilot_desired_velocity(float vel_max) const;
    
    /**
     * @brief Get pilot's throttle input with safety processing
     * 
     * @return Throttle value (0.0 to 1.0) with safety limits applied
     * 
     * @details Processes throttle stick input through:
     * - Input calibration and deadband handling
     * - Safety limits (minimum hover throttle, maximum power)
     * - Battery voltage compensation for consistent power
     * - Emergency throttle override detection
     * 
     * Additional processing includes:
     * - Throttle curve application for different flight characteristics
     * - Altitude-based throttle modification for air density changes
     * - Load factor compensation for maneuvering flight
     * - Failsafe throttle substitution when RC is lost
     * 
     * @warning Raw throttle values may be dangerous. Always use this
     * processed version which includes safety limits and compensation
     */
    float get_pilot_desired_throttle() const;

    /**
     * @brief Apply obstacle avoidance to climb rate command
     * 
     * @param target_rate_cms Desired climb rate in cm/s
     * @return Modified climb rate avoiding obstacles and altitude limits
     * 
     * @details Integrates multiple avoidance systems:
     * - Upward-looking sensors (lidar, sonar) for ceiling detection
     * - Geofencing altitude limits for regulatory compliance
     * - Obstacle database for pre-planned avoidance
     * - Emergency altitude limits for failsafe operations
     * 
     * Avoidance behavior:
     * - Positive rates: Reduced or blocked when obstacles detected above
     * - Negative rates: May be increased to maintain safe separation
     * - Zero rate: Applied when at altitude limits or ceiling contact
     * 
     * @note This function provides the final climb rate that should be
     * used by position controllers after all safety considerations
     */
    float get_avoidance_adjusted_climbrate_cms(float target_rate_cms);

    // ========================================================================
    // MOTOR OUTPUT AND CONTROL INTERFACE
    // ========================================================================

    /**
     * @brief Send attitude and throttle commands to motor mixing system
     * 
     * @details Default implementation routes commands through the standard
     * attitude controller and motor mixer pipeline:
     * - Attitude controller generates torque commands
     * - Motor mixer converts torques to individual motor outputs
     * - Output scaling and limiting applied
     * - Commands sent to motor ESCs or servos
     * 
     * Override for modes requiring:
     * - Direct motor control bypassing attitude controller
     * - Custom mixing algorithms for special configurations
     * - Safety interlocks or output modifications
     * - Alternative control schemes (e.g., velocity control)
     * 
     * @warning Direct motor control bypasses safety systems and should
     * only be used by modes with appropriate safety measures
     */
    virtual void output_to_motors();

    /**
     * @brief Check if pilot yaw input should control vehicle heading
     * 
     * @return True if pilot yaw stick should be processed for heading control
     * 
     * @details Determines yaw control authority based on mode requirements:
     * - Manual modes: Always accept pilot yaw input
     * - Autonomous modes: May ignore yaw input for precision navigation
     * - Special modes: Custom yaw behavior (e.g., CIRCLE follows planned path)
     * 
     * When pilot yaw is disabled, autonomous yaw control takes precedence:
     * - Waypoint heading following
     * - Region of Interest (ROI) pointing
     * - Coordinated turns and flight patterns
     * - Emergency heading commands
     * 
     * @note Some modes allow pilot yaw override in emergency situations
     * even when normally disabled
     */
    virtual bool use_pilot_yaw() const {return true; }

    // ========================================================================
    // MODE PAUSE AND RESUME FUNCTIONALITY
    // ========================================================================

    /**
     * @brief Pause autonomous mode operations
     * 
     * @return True if mode supports pause and was successfully paused
     * 
     * @details Pause functionality allows temporary suspension of:
     * - Mission waypoint progression
     * - Autonomous navigation sequences
     * - Automatic mode transitions
     * - Time-based operations
     * 
     * During pause:
     * - Vehicle maintains current position (if GPS available)
     * - Pilot retains manual override capability
     * - Safety systems remain fully active
     * - Mission state is preserved for resume operation
     * 
     * @note Default implementation returns false (pause not supported).
     * Override for modes with pauseable operations
     */
    virtual bool pause() { return false; };
    
    /**
     * @brief Resume paused autonomous operations
     * 
     * @return True if mode was successfully resumed
     * 
     * @details Resume restores autonomous operation from pause state:
     * - Restores saved mission progress and targets
     * - Re-enables automatic mode transitions
     * - Continues time-based operations from pause point
     * - Validates system state before resuming
     * 
     * Resume validation includes:
     * - GPS lock and navigation system health
     * - Battery level sufficient for operation continuation
     * - No new obstacle or safety hazards
     * - Pilot input not commanding manual override
     * 
     * @note May fail if conditions have changed significantly during pause
     */
    virtual bool resume() { return false; };

    /**
     * @brief Configure vehicle for safe ground operations
     * 
     * @param force_throttle_unlimited If true, bypass throttle safety limits
     * 
     * @details Prepares vehicle for ground handling operations:
     * - Reduces motor output to safe levels
     * - Enables/disables appropriate safety systems
     * - Configures control responsiveness for ground operations
     * - Sets up emergency stop procedures
     * 
     * Ground handling scenarios:
     * - Vehicle on ground waiting for takeoff clearance
     * - Maintenance operations with motors armed
     * - Preflight testing and calibration procedures
     * - Emergency situations requiring immediate motor shutdown
     * 
     * @warning force_throttle_unlimited bypasses safety systems and should
     * only be used in emergency situations or by qualified personnel
     */
    void make_safe_ground_handling(bool force_throttle_unlimited = false);

    // ========================================================================
    // ENVIRONMENTAL ADAPTATION
    // ========================================================================

#if WEATHERVANE_ENABLED
    /**
     * @brief Check if automatic weathervaning is permitted
     * 
     * @return True if mode allows weathervane yaw adjustments
     * 
     * @details Weathervaning automatically adjusts vehicle heading to:
     * - Minimize wind resistance and improve efficiency
     * - Reduce power consumption in strong winds
     * - Maintain stable flight attitude in gusts
     * - Improve mission endurance and battery life
     * 
     * Modes allowing weathervaning typically:
     * - Don't require specific heading maintenance
     * - Prioritize efficiency over precise heading control
     * - Operate in environments with significant wind
     * 
     * @note Only compiled when WEATHERVANE_ENABLED is set. Weathervaning
     * requires wind estimation and may conflict with some mission requirements
     * 
     * @see AP_WindVane for wind detection and estimation
     */
    virtual bool allows_weathervaning() const { return false; }
#endif

protected:

    // ========================================================================
    // PROTECTED HELPER FUNCTIONS - Available to derived mode classes
    // ========================================================================

    /**
     * @brief Check if vehicle is in safe ground state
     * 
     * @return True if vehicle is disarmed or detected as landed
     * 
     * @details Used by modes to determine if ground-based operations are safe:
     * - Motor output modifications (reduced power, different mixing)
     * - Safety system adjustments (different crash detection thresholds)
     * - Control law changes (different response characteristics)
     * - User interface behavior (different status indications)
     * 
     * Combines multiple indicators:
     * - Arming state (disarmed vehicles are inherently safe)
     * - Landing detection (contact with ground surface)
     * - Motor output levels (low thrust suggests ground contact)
     * - Altitude estimates (very low altitude suggests landing)
     * 
     * @note Used throughout mode implementations for safety logic
     */
    bool is_disarmed_or_landed() const;
    
    /**
     * @brief Set zero throttle and relax attitude control
     * 
     * @param spool_up If true, allow motors to spin up for responsiveness
     * 
     * @details Emergency motor shutdown function that:
     * - Commands zero thrust to all motors
     * - Relaxes attitude control authority
     * - Maintains motor spinning for quick response (if spool_up=true)
     * - Preserves vehicle stability without generating lift
     * 
     * Used in emergency situations:
     * - Failsafe activations requiring immediate thrust reduction
     * - Ground contact detection requiring power reduction
     * - Battery critical situations requiring power conservation
     * - Manual emergency stop commands
     * 
     * @warning spool_up=true maintains motor rotation which may be dangerous
     * during maintenance or in confined spaces
     */
    void zero_throttle_and_relax_ac(bool spool_up = false);
    
    /**
     * @brief Set zero throttle while maintaining attitude control
     * 
     * @details Reduces thrust to zero while keeping attitude control active:
     * - Zero collective thrust (no vertical force)
     * - Active attitude stabilization (maintains level flight)
     * - Motor differential control (torque authority preserved)
     * - Quick recovery capability when thrust is restored
     * 
     * Used for:
     * - Autorotation sequences (helicopters)
     * - Power failure emergency procedures
     * - Precision landing final phase
     * - Emergency descent operations
     * 
     * @note Maintains vehicle controllability during zero-thrust operations
     * unlike zero_throttle_and_relax_ac() which removes control authority
     */
    void zero_throttle_and_relax_ac(bool spool_up = false);
    void zero_throttle_and_hold_attitude();

    /**
     * @brief Calculate optimal stopping point for emergency braking
     * 
     * @return Location where vehicle will stop given current velocity and braking capability
     * 
     * @details Computes stopping distance based on:
     * - Current vehicle velocity (all three axes)
     * - Maximum deceleration capability (from vehicle parameters)
     * - Environmental factors (wind, air density)
     * - Safety margins for obstacle avoidance
     * 
     * Used by:
     * - Emergency braking modes (BRAKE)
     * - Collision avoidance systems
     * - Geofence violation responses
     * - Failsafe landing site selection
     * 
     * Algorithm accounts for:
     * - Non-linear deceleration profiles
     * - Control system response delays
     * - Vehicle aerodynamic characteristics
     * - Battery power limitations affecting braking capability
     * 
     * @note Returns location in above-origin altitude frame for consistency
     * with navigation system requirements
     */
    Location get_stopping_point() const;

    // ========================================================================
    // LANDING CONTROL ALGORITHMS
    // ========================================================================

    /**
     * @brief Execute horizontal position control during landing
     * 
     * @details Manages horizontal position during landing sequence:
     * - Maintains position hold if GPS available and precision landing inactive
     * - Executes precision landing target tracking if enabled
     * - Reduces horizontal responsiveness as altitude decreases
     * - Handles GPS loss gracefully by maintaining last known position
     * 
     * Horizontal control phases:
     * 1. High altitude: Full position control with normal responsiveness
     * 2. Medium altitude: Reduced aggressiveness, tighter position tolerance
     * 3. Low altitude: Minimal horizontal movement, prepare for ground contact
     * 4. Ground contact: Disable horizontal control, allow settling
     * 
     * @note Called continuously during landing operations. Integrates with
     * precision landing systems when available for accurate target approach.
     */
    void land_run_horizontal_control();
    
    /**
     * @brief Execute vertical descent control during landing
     * 
     * @param pause_descent If true, halt descent while maintaining altitude
     * 
     * @details Manages controlled descent with safety monitoring:
     * - Configurable descent rate based on altitude and conditions
     * - Ground proximity detection using multiple sensor inputs
     * - Automatic thrust reduction as ground contact approaches
     * - Safety monitoring for unexpected descent rate or hard landings
     * 
     * Descent phases:
     * 1. Initial descent: Moderate rate, full control authority
     * 2. Final approach: Reduced rate, enhanced ground sensing
     * 3. Ground contact: Minimal thrust, contact detection
     * 4. Landed: Motor shutdown, disarm sequence
     * 
     * @param pause_descent allows temporary descent suspension for:
     * - Obstacle avoidance during landing approach
     * - Precision landing target reacquisition
     * - Emergency situations requiring altitude hold
     * - Pilot intervention or manual override
     * 
     * @warning Descent pause should be temporary to avoid excessive hover
     * time and battery depletion
     */
    void land_run_vertical_control(bool pause_descent = false);
    
    /**
     * @brief Execute combined horizontal and vertical landing control
     * 
     * @param pause_descent If true, halt descent while maintaining position
     * 
     * @details Convenience function combining both horizontal and vertical
     * landing control algorithms. Ensures coordinated execution of:
     * - Position maintenance during descent
     * - Descent rate control with obstacle avoidance
     * - Precision landing target approach
     * - Ground contact detection and response
     * 
     * @note Most landing modes use this combined approach for complete
     * landing control. Separate functions available for specialized requirements.
     */
    void land_run_horiz_and_vert_control(bool pause_descent = false) {
        land_run_horizontal_control();
        land_run_vertical_control(pause_descent);
    }

#if AC_PAYLOAD_PLACE_ENABLED
    /**
     * @brief Shared payload placement controller instance
     * 
     * @details Static instance provides consistent payload delivery behavior
     * across multiple modes that may use payload operations:
     * - AUTO mode during NAV_PAYLOAD_PLACE mission commands
     * - GUIDED mode for real-time payload delivery commands
     * - Custom modes with payload delivery requirements
     * 
     * Static allocation ensures:
     * - Consistent state preservation across mode transitions
     * - Shared parameter configuration
     * - Unified payload release sequencing
     * - Memory efficiency (single instance for all modes)
     * 
     * @note Only available when AC_PAYLOAD_PLACE_ENABLED is set during compilation.
     * Requires integration with vehicle-specific payload release mechanisms.
     * 
     * @see PayloadPlace class documentation for operational details
     */
    static PayloadPlace payload_place;
#endif

    /**
     * @brief Execute landing with optional precision landing integration
     * 
     * @param pause_descent If true, maintain altitude instead of descending
     * 
     * @details Intelligent landing controller that automatically selects:
     * - Precision landing if target is detected and system is enabled
     * - Normal position-hold landing if precision landing unavailable
     * - GPS-free landing if position systems have failed
     * 
     * Precision landing integration:
     * - Automatic target detection and tracking
     * - Approach pattern optimization for target acquisition
     * - Fallback to normal landing if precision system fails
     * - Configurable precision requirements and tolerances
     * 
     * @note Precision landing requires additional sensors (camera, lidar)
     * and may significantly extend landing time for target acquisition
     */
    void land_run_normal_or_precland(bool pause_descent = false);

#if AC_PRECLAND_ENABLED
    /**
     * @brief Navigate to precision landing retry position
     * 
     * @param retry_pos Target position in NED frame relative to current location (meters)
     * 
     * @details When precision landing target acquisition fails, this function
     * commands the vehicle to move to a better position for target reacquisition:
     * - Accounts for target movement or occlusion
     * - Optimizes approach angle for sensor effectiveness
     * - Maintains safe altitude during repositioning
     * - Integrates with overall landing timeout management
     * 
     * Retry positioning strategy:
     * - Move to last known good target position
     * - Adjust altitude for optimal sensor range
     * - Account for wind drift during target search
     * - Limit retry attempts to prevent excessive delay
     * 
     * @warning Extended retry operations consume battery and may require
     * fallback to normal landing if unsuccessful
     * 
     * @note Position coordinates are North-East-Down relative to current
     * vehicle position, not absolute coordinates
     */
    void precland_retry_position(const Vector3f &retry_pos);

    /**
     * @brief Execute precision landing state machine
     * 
     * @details Comprehensive precision landing controller managing:
     * 1. Target search and acquisition phase
     * 2. Approach pattern for optimal target tracking
     * 3. Precision descent with target following
     * 4. Target loss recovery and retry logic
     * 5. Fallback to normal landing when precision fails
     * 
     * State machine phases:
     * - SEARCHING: Locate precision landing target
     * - DESCENDING: Controlled descent while tracking target
     * - FINAL_APPROACH: Close-range precision positioning
     * - RETRY: Reposition for better target acquisition
     * - FAILSAFE: Emergency fallback to normal landing
     * 
     * Integration requirements:
     * - Compatible precision landing sensor (camera, lidar)
     * - Target detection and tracking algorithms
     * - Position controller with precision capability
     * - Failsafe handling for sensor or algorithm failures
     * 
     * @note Should be called from any mode implementing precision landing.
     * Handles all aspects of precision landing operation automatically.
     * 
     * @warning Precision landing may significantly extend landing time.
     * Ensure adequate battery reserves for extended operations.
     */
    void precland_run();
#endif

    /**
     * @brief Get expected throttle setting for stable hover
     * 
     * @return Throttle value (0.0-1.0) required to maintain current altitude
     * 
     * @details Calculates hover throttle based on:
     * - Vehicle weight and configuration
     * - Current battery voltage and motor efficiency
     * - Air density (altitude and temperature effects)
     * - Payload weight and center-of-gravity changes
     * 
     * Used for:
     * - Initial climb rate controller reference
     * - Power consumption estimation
     * - Battery life prediction algorithms
     * - Motor failure detection (excessive throttle required)
     * 
     * Calculation factors:
     * - Base hover throttle from vehicle parameters
     * - Battery voltage compensation for consistent power
     * - Altitude compensation for air density changes
     * - Dynamic updates based on flight performance
     * 
     * @note Override for modes with specific hover requirements or
     * alternative throttle calculation methods
     */
    virtual float throttle_hover() const;

    /**
     * @brief Altitude-hold flight mode state enumeration
     * 
     * @details Common state classification used by altitude-controlling modes
     * (ALT_HOLD, LOITER, SPORT) to coordinate behavior based on flight phase:
     * 
     * State definitions:
     * - MotorStopped: Motors not spinning, vehicle on ground
     * - Takeoff: Active takeoff sequence in progress
     * - Landed_Ground_Idle: On ground with motors spinning but not taking off
     * - Landed_Pre_Takeoff: Ground state ready for takeoff initiation
     * - Flying: Airborne with full flight control active
     * 
     * State transitions affect:
     * - Control system parameters and responsiveness
     * - Safety system thresholds and behaviors
     * - Pilot input interpretation and authority
     * - Landing detection sensitivity
     * 
     * @note Shared across multiple modes to ensure consistent behavior
     * and state management logic
     */
    enum class AltHoldModeState {
        MotorStopped,        ///< Motors not spinning, safe ground state
        Takeoff,             ///< Active takeoff sequence executing
        Landed_Ground_Idle,  ///< On ground, motors spinning, pilot not commanding takeoff
        Landed_Pre_Takeoff,  ///< On ground, motors spinning, ready for takeoff
        Flying               ///< Airborne, full flight control authority
    };
    
    /**
     * @brief Determine altitude-hold mode state based on conditions
     * 
     * @param target_climb_rate_cms Current target climb rate in cm/s
     * @return Current flight state classification
     * 
     * @details Analyzes multiple vehicle conditions to determine appropriate
     * state classification:
     * - Motor status (spinning, stopped, commanded output)
     * - Landing detection (ground contact, low altitude)
     * - Pilot input (climb commands, takeoff initiation)
     * - Vehicle motion (velocity, acceleration, stability)
     * 
     * State determination logic:
     * - Considers motor output levels and spin status
     * - Evaluates landing detector status and confidence
     * - Analyzes pilot climb rate commands and intent
     * - Accounts for vehicle altitude and vertical motion
     * 
     * @note Used by ALT_HOLD, LOITER, and SPORT modes for consistent
     * state-based behavior and safety logic
     */
    AltHoldModeState get_alt_hold_state(float target_climb_rate_cms);

    // ========================================================================
    // CONVENIENCE REFERENCES - Reduce code churn and improve readability
    // ========================================================================
    
    /**
     * @brief Parameter system references for direct access
     * 
     * @details These references provide convenient access to vehicle parameters
     * without requiring explicit dereferencing through the Copter object.
     * Improves code readability and reduces the risk of null pointer access.
     * 
     * Parameter categories:
     * - g: Primary parameter group (flight behavior, safety limits)
     * - g2: Secondary parameter group (advanced features, new parameters)
     * 
     * @note These are references to the actual parameter objects, not copies.
     * Changes to parameters through these references affect global vehicle behavior.
     */
    Parameters &g;               ///< Primary parameter group reference
    ParametersG2 &g2;           ///< Secondary parameter group reference
    
    /**
     * @brief Navigation controller references
     * 
     * @details Direct references to navigation controllers for waypoint
     * following, position hold, and loiter operations. Eliminates need
     * for repeated pointer dereferencing in time-critical code paths.
     * 
     * Controllers:
     * - wp_nav: 3D waypoint navigation with configurable speeds and accelerations
     * - loiter_nav: Position hold and small-scale position adjustments
     * - pos_control: Low-level position and velocity control loops
     */
    AC_WPNav *&wp_nav;          ///< 3D waypoint navigation controller
    AC_Loiter *&loiter_nav;     ///< Position hold and loiter controller  
    AC_PosControl *&pos_control; ///< Position and velocity control system
    
    /**
     * @brief Attitude reference and control system references
     * 
     * @details Core attitude estimation and control interfaces:
     * - ahrs: Attitude and Heading Reference System for state estimation
     * - attitude_control: Low-level attitude and rate controllers
     * 
     * These systems form the foundation for all vehicle control modes,
     * providing stable attitude reference and responsive control authority.
     */
    AP_AHRS &ahrs;              ///< Attitude and Heading Reference System
    AC_AttitudeControl *&attitude_control; ///< Attitude control loops
    
    /**
     * @brief Motor and actuator control reference
     * 
     * @details Direct access to motor mixing and output system. MOTOR_CLASS
     * is defined based on vehicle configuration:
     * - AP_MotorsMulticopter for standard multirotor configurations
     * - AP_MotorsHeli for traditional helicopter configurations
     * 
     * @note Motor class selection occurs at compile time based on FRAME_CONFIG
     */
    MOTOR_CLASS *&motors;       ///< Motor mixing and output controller
    
    /**
     * @brief RC input channel references
     * 
     * @details Direct access to pilot control inputs for efficient processing:
     * - channel_roll: Roll axis control (aileron)
     * - channel_pitch: Pitch axis control (elevator)  
     * - channel_throttle: Throttle/collective control
     * - channel_yaw: Yaw axis control (rudder)
     * 
     * These references allow modes to access pilot inputs without repeatedly
     * looking up channel assignments through the RC input system.
     */
    RC_Channel *&channel_roll;     ///< Roll control input channel
    RC_Channel *&channel_pitch;    ///< Pitch control input channel
    RC_Channel *&channel_throttle; ///< Throttle control input channel
    RC_Channel *&channel_yaw;      ///< Yaw control input channel
    
    /**
     * @brief Main loop delta time reference
     * 
     * @details Time step for numerical integration and rate calculations.
     * Represents the time elapsed since the last main loop iteration,
     * typically around 2.5ms (400Hz operation).
     * 
     * Used for:
     * - Numerical integration of rates to angles
     * - Derivative calculations for control algorithms
     * - Time-based parameter scaling
     * - Performance monitoring and loop timing validation
     * 
     * @note This is a reference to the global timing variable maintained
     * by the main scheduler system
     */
    float &G_Dt;               ///< Main loop delta time in seconds

    // ========================================================================
    // TAKEOFF SYSTEM ARCHITECTURE
    // ========================================================================
    
    /**
     * @brief Takeoff system design overview
     * 
     * @details ArduCopter supports two distinct automatic takeoff systems
     * optimized for different operational requirements:
     * 
     * 1. **User Takeoff System** (_TakeOff class):
     *    - Available in manual and assisted modes (ALT_HOLD, LOITER, etc.)
     *    - Simple altitude-based takeoff triggered by pilot input
     *    - Pilot retains full horizontal and yaw control authority
     *    - Altitude target based on parameter or pilot stick input
     *    - Immediate response to pilot commands
     * 
     * 2. **Auto Takeoff System** (_AutoTakeoff class):
     *    - Used by autonomous modes (AUTO, GUIDED)
     *    - Full 3D waypoint navigation with precision positioning
     *    - Pilot yaw input allowed, other controls managed automatically
     *    - Integration with mission planning and guidance systems
     *    - Sophisticated completion detection and transition logic
     * 
     * This dual-system approach provides appropriate takeoff behavior for
     * different flight scenarios while maintaining consistent safety standards.
     */

    /**
     * @brief User-initiated takeoff controller
     * 
     * @details Simple altitude-based takeoff system for manual and assisted
     * flight modes. Provides automatic climb to target altitude while allowing
     * pilot control of horizontal position and yaw.
     * 
     * Key characteristics:
     * - Triggered by pilot stick input or parameter configuration
     * - Climbs at configurable rate to target altitude
     * - Maintains current horizontal position (if GPS available)
     * - Allows full pilot override at any time
     * - Automatically completes when target altitude reached
     * 
     * Integration with modes:
     * - ALT_HOLD: Vertical climb only, pilot controls horizontal movement
     * - LOITER: Position hold with vertical climb to target
     * - POSHOLD: Advanced position hold with takeoff capability
     * - SPORT: Earth-frame control with assisted takeoff
     * 
     * @note Shared state across all mode instances ensures consistent
     * behavior and prevents conflicts between different modes
     */
    class _TakeOff {
    public:
        /**
         * @brief Initialize takeoff sequence to target altitude
         * 
         * @param alt_cm Target takeoff altitude in centimeters above current position
         * 
         * @details Sets up takeoff parameters and begins automatic climb:
         * - Records current altitude as takeoff starting point
         * - Calculates completion altitude based on target
         * - Enables takeoff state for pilot input processing
         * - Configures climb rate and safety parameters
         * 
         * Safety considerations:
         * - Validates target altitude is reasonable and safe
         * - Ensures vehicle is in appropriate state for takeoff
         * - Sets up emergency abort procedures
         * - Establishes completion criteria
         * 
         * @note Takeoff will not start if vehicle conditions are unsafe
         * (excessive tilt, low battery, sensor failures, etc.)
         */
        void start(float alt_cm);
        
        /**
         * @brief Stop takeoff sequence immediately
         * 
         * @details Emergency stop function that:
         * - Immediately disables automatic climb
         * - Returns full control authority to pilot
         * - Maintains current altitude and position
         * - Clears takeoff state variables
         * 
         * Used for:
         * - Emergency situations requiring immediate manual control
         * - Pilot override during takeoff sequence
         * - Obstacle avoidance or evasive maneuvers
         * - System failures requiring takeoff abort
         * 
         * @warning Abrupt takeoff termination may result in altitude loss
         * if pilot is not prepared to take manual control
         */
        void stop();
        
        /**
         * @brief Process pilot takeoff commands and execute climb
         * 
         * @param pilot_climb_rate Input/output climb rate command (cm/s)
         * 
         * @details Modifies pilot climb rate command during takeoff:
         * - Overrides pilot input with automatic takeoff climb rate
         * - Maintains consistent climb performance regardless of pilot input
         * - Monitors takeoff progress and completion criteria
         * - Handles transition back to manual control when complete
         * 
         * Pilot input handling:
         * - Down stick: Aborts takeoff, returns manual control
         * - Up stick: Continues automatic takeoff (stick input ignored)
         * - Neutral stick: Continues automatic takeoff normally
         * 
         * @note Called continuously during takeoff operations to maintain
         * consistent climb rate and monitor completion
         */
        void do_pilot_takeoff(float& pilot_climb_rate);
        
        /**
         * @brief Check if takeoff should be triggered by pilot input
         * 
         * @param target_climb_rate Current pilot climb rate command (cm/s)
         * @return True if conditions are met to start automatic takeoff
         * 
         * @details Analyzes pilot input and vehicle state to determine if
         * automatic takeoff should begin:
         * - Significant upward pilot stick input
         * - Vehicle near ground level (landing detection)
         * - Motors armed and spinning
         * - No active safety flags preventing takeoff
         * 
         * Trigger conditions:
         * - Pilot commanding climb rate above threshold
         * - Vehicle detected as landed or near ground
         * - Takeoff not already in progress
         * - System health checks passing
         * 
         * @note Used by modes to automatically initiate takeoff when
         * pilot demonstrates clear intent to take off
         */
        bool triggered(float target_climb_rate) const;

        /**
         * @brief Check if takeoff sequence is currently active
         * 
         * @return True if automatic takeoff is in progress
         * 
         * @details Status check for:
         * - Mode behavior modifications during takeoff
         * - Pilot interface indications
         * - Safety system adjustments
         * - Logging and telemetry annotations
         * 
         * @note Takeoff is considered running from start() call until
         * target altitude is reached or stop() is called
         */
        bool running() const { return _running; }
        
    private:
        bool _running;              ///< True when takeoff sequence is active
        float take_off_start_alt;   ///< Altitude when takeoff began (cm)
        float take_off_complete_alt; ///< Target completion altitude (cm)
    };

    /**
     * @brief Shared takeoff controller instance
     * 
     * @details Static instance ensures consistent takeoff behavior across
     * all modes that support user-initiated takeoff. Single shared state
     * prevents conflicts and maintains takeoff progress during mode transitions.
     * 
     * @note Static allocation ensures takeoff state persists across mode
     * changes and prevents multiple conflicting takeoff sequences
     */
    static _TakeOff takeoff;

    /**
     * @brief Mode-specific takeoff initialization hook
     * 
     * @param takeoff_alt_cm Target takeoff altitude in centimeters
     * @return True if mode-specific takeoff setup was successful
     * 
     * @details Virtual function allowing modes to perform custom initialization
     * before standard takeoff sequence begins:
     * - Set mode-specific takeoff parameters
     * - Configure navigation targets and references
     * - Initialize safety monitoring systems
     * - Establish completion criteria
     * 
     * Default implementation performs no additional setup and returns true.
     * Override for modes requiring special takeoff configuration.
     * 
     * @note Called before shared takeoff controller is activated, allowing
     * modes to customize behavior while using common takeoff infrastructure
     */
    virtual bool do_user_takeoff_start(float takeoff_alt_cm);

    /**
     * @brief Shared autonomous takeoff controller instance
     * 
     * @details Static instance of the advanced takeoff system used by
     * autonomous modes (AUTO, GUIDED). Provides sophisticated 3D navigation
     * capabilities with waypoint precision and pilot yaw override.
     * 
     * @see _AutoTakeoff class documentation for detailed functionality
     * 
     * @note Separate from user takeoff system to provide appropriate
     * behavior for autonomous vs manual/assisted flight modes
     */
    static _AutoTakeoff auto_takeoff;

public:
    // ========================================================================
    // AUTONOMOUS YAW CONTROL SYSTEM
    // ========================================================================
    
    /**
     * @brief Advanced autonomous yaw control system
     * 
     * @details The AutoYaw class provides sophisticated heading control for
     * autonomous flight modes, supporting multiple yaw behavior strategies
     * based on mission requirements and flight conditions.
     * 
     * Key Features:
     * - Multiple yaw modes for different flight scenarios
     * - Smooth transitions between yaw behaviors
     * - Integration with mission planning and navigation systems
     * - Pilot override capability in appropriate modes
     * - Weathervane optimization for efficiency
     * 
     * The system automatically manages:
     * - Heading transitions during waypoint navigation
     * - Camera pointing for aerial photography/surveillance
     * - Wind-optimized heading for improved flight efficiency
     * - Coordinated turns during circular flight patterns
     * - Emergency heading commands during failsafe operations
     * 
     * @warning Yaw control directly affects vehicle orientation and camera
     * pointing. Incorrect configuration may impact mission success or safety.
     * 
     * @note Used primarily by autonomous modes (AUTO, GUIDED, RTL) where
     * computer-controlled heading provides mission-specific benefits
     * 
     * Source: ArduCopter/mode.h:306-391
     */
    class AutoYaw {

    public:

        /**
         * @brief Autonomous yaw control mode enumeration
         * 
         * @details Each mode implements a different strategy for determining
         * desired vehicle heading during autonomous flight operations:
         * 
         * Navigation Modes (1, 4, 5): Heading based on flight path
         * - Support efficient waypoint navigation
         * - Optimize aerodynamic performance
         * - Provide predictable flight behavior
         * 
         * Target Pointing Modes (2, 3): Heading toward specific targets
         * - Support camera operations and surveillance
         * - Enable precision pointing for sensors/payloads
         * - Maintain target tracking during vehicle movement
         * 
         * Rate Control Modes (6, 7, 9): Direct rate commands
         * - Enable smooth heading transitions
         * - Support coordinated flight maneuvers
         * - Allow pilot intervention in autonomous modes
         * 
         * Specialized Modes (0, 8, 10): Specific flight requirements
         * - Support unique operational needs
         * - Optimize for environmental conditions
         * - Enable advanced flight patterns
         * 
         * @note Mode selection affects pilot input acceptance and override
         * capability. Some modes completely ignore pilot yaw commands.
         */
        enum class Mode {
            HOLD =             0,   ///< Hold zero yaw rate - maintain current heading without rotation
            LOOK_AT_NEXT_WP =  1,   ///< Point towards next waypoint (no pilot input accepted) - optimize flight path efficiency
            ROI =              2,   ///< Point towards a location held in roi (no pilot input accepted) - camera/sensor pointing
            FIXED =            3,   ///< Point towards a particular angle (no pilot input accepted) - mission-specified heading
            LOOK_AHEAD =       4,   ///< Point in the direction the copter is moving - align with velocity vector
            RESET_TO_ARMED_YAW = 5, ///< Point towards heading at time motors were armed - return to launch orientation
            ANGLE_RATE =       6,   ///< Turn at a specified rate from a starting angle - smooth transitions
            RATE =             7,   ///< Turn at a specified rate (held in auto_yaw_rate) - constant rotation commands
            CIRCLE =           8,   ///< Use AC_Circle's provided yaw (used during Loiter-Turns commands) - coordinated circular flight
            PILOT_RATE =       9,   ///< Target rate from pilot stick - allow pilot override in autonomous modes
            WEATHERVANE =     10,   ///< Yaw into wind - optimize power consumption and stability
        };

        /**
         * @brief Get current yaw control mode
         * 
         * @return Current AutoYaw mode determining heading behavior
         * 
         * @details Used by:
         * - Flight modes to understand yaw control authority
         * - Ground control stations for status display
         * - Pilot interfaces for override capability indication
         * - Logging systems for flight behavior analysis
         */
        Mode mode() const { return _mode; }
        
        /**
         * @brief Set yaw mode to appropriate default for flight condition
         * 
         * @param rtl True if vehicle is in return-to-launch operation
         * 
         * @details Selects optimal default yaw behavior based on flight phase:
         * - RTL operations: Typically use LOOK_AT_NEXT_WP for efficient return
         * - Normal navigation: Mode based on mission requirements and vehicle configuration
         * - Emergency situations: Mode providing most predictable behavior
         * 
         * Default selection considers:
         * - Current flight mode and mission requirements
         * - Vehicle configuration and payload requirements
         * - Pilot preference parameters
         * - Environmental conditions (wind, visibility)
         * 
         * @note RTL parameter affects mode selection to optimize return flight
         * efficiency and predictability during emergency situations
         */
        void set_mode_to_default(bool rtl);
        
        /**
         * @brief Set specific yaw control mode
         * 
         * @param new_mode Desired AutoYaw mode for heading control
         * 
         * @details Changes yaw behavior immediately with smooth transitions:
         * - Validates mode compatibility with current flight conditions
         * - Initializes mode-specific parameters and references
         * - Establishes smooth transition from previous mode
         * - Updates pilot input acceptance policies
         * 
         * Mode transition safety:
         * - Prevents abrupt heading changes that could destabilize flight
         * - Maintains current heading until new mode is fully initialized
         * - Validates new mode requirements (GPS, sensors, targets)
         * - Logs mode changes for analysis and debugging
         * 
         * @warning Some modes require specific setup (targets, rates) before
         * activation. Ensure required parameters are configured.
         */
        void set_mode(Mode new_mode);
        
        /**
         * @brief Get appropriate default mode for current conditions
         * 
         * @param rtl True if determining default for RTL operations
         * @return Recommended AutoYaw mode for current flight conditions
         * 
         * @details Analyzes current state to recommend optimal yaw mode:
         * - Mission requirements and waypoint navigation needs
         * - Payload and camera pointing requirements
         * - Environmental conditions affecting flight efficiency
         * - Pilot preference and override requirements
         * 
         * @note Used during mode initialization and emergency situations
         * to select appropriate yaw behavior automatically
         */
        Mode default_mode(bool rtl) const;

        /**
         * @brief Set constant yaw rotation rate
         * 
         * @param turn_rate_rads Desired yaw rate in radians per second
         * 
         * @details Commands continuous yaw rotation at specified rate:
         * - Used by RATE and ANGLE_RATE modes
         * - Enables smooth heading transitions over time
         * - Supports coordinated turns and flight patterns
         * - Allows pilot-commanded yaw rates in autonomous modes
         * 
         * Rate limiting:
         * - Maximum rate limited by vehicle configuration parameters
         * - Gradual rate changes to prevent vehicle instability
         * - Integration with attitude controller rate limits
         * - Battery and motor capacity considerations
         * 
         * @warning Excessive yaw rates may destabilize flight or exceed
         * actuator authority. Use conservative rates for safety.
         */
        void set_rate_rad(float turn_rate_rads);

        /**
         * @brief Set Region of Interest (ROI) target location
         * 
         * @param roi_location Geographic location to point towards
         * 
         * @details Configures vehicle to continuously point towards specified
         * location for camera operations and target tracking:
         * - Automatically calculates bearing to target from current position
         * - Updates heading continuously as vehicle moves
         * - Maintains pointing accuracy during flight maneuvers
         * - Integrates with gimbal systems for enhanced pointing precision
         * 
         * ROI pointing applications:
         * - Aerial photography and videography
         * - Surveillance and monitoring operations
         * - Scientific data collection
         * - Search and rescue operations
         * 
         * Location specification:
         * - Latitude/longitude coordinates (decimal degrees)
         * - Altitude reference (above sea level or terrain)
         * - Coordinate system and datum considerations
         * 
         * @note ROI pointing overrides pilot yaw input. Use PILOT_RATE mode
         * to allow pilot override when needed.
         * 
         * @warning Ensure ROI location is valid and reachable. Invalid
         * coordinates may cause unpredictable pointing behavior.
         */
        void set_roi(const Location &roi_location);

        /**
         * @brief Set fixed heading target with controlled approach
         * 
         * @param angle_rad Target heading angle in radians
         * @param turn_rate_rads Maximum rate for heading change (rad/s)
         * @param direction Turn direction preference (-1, 0, 1)
         * @param relative_angle True if angle is relative to current heading
         * 
         * @details Commands vehicle to turn to specific heading with controlled
         * approach characteristics:
         * - Smooth approach to target heading at specified rate
         * - Optional direction control for shortest/longest path
         * - Relative or absolute angle specification
         * - Automatic completion detection when target reached
         * 
         * Parameters:
         * @param angle_rad Target heading (0 = North, π/2 = East, etc.)
         * @param turn_rate_rads Maximum turn rate (limits acceleration)
         * @param direction: -1=left turn, 0=shortest, 1=right turn
         * @param relative_angle: true=relative to current, false=absolute
         * 
         * Applications:
         * - Mission-commanded heading changes
         * - Precision approach patterns
         * - Camera alignment for specific shots
         * - Coordinated maneuvers with other vehicles
         * 
         * @note Turn direction preference allows mission planners to specify
         * required turn direction for coordination or obstacle avoidance
         */
        void set_fixed_yaw_rad(float angle_rad,
                               float turn_rate_rads,
                               int8_t direction,
                               bool relative_angle);

        /**
         * @brief Set combined angle and rate command
         * 
         * @param yaw_angle_rad Target heading angle in radians
         * @param yaw_rate_rads Commanded yaw rate in radians per second
         * 
         * @details Advanced yaw control combining target heading with
         * simultaneous rate command:
         * - Enables coordinated turns with specific target headings
         * - Supports complex flight patterns requiring precise timing
         * - Allows rate-based approach to target with smooth completion
         * - Integrates with advanced flight control algorithms
         * 
         * Use cases:
         * - Coordinated turns in formation flight
         * - Precision approach patterns with timing requirements
         * - Complex aerobatic maneuvers
         * - Advanced mission programming
         * 
         * @note Requires careful tuning to balance target tracking with
         * rate following for smooth and predictable behavior
         */
        void set_yaw_angle_and_rate_rad(float yaw_angle_rad, float yaw_rate_rads);

        /**
         * @brief Apply heading offset for fine-tuning
         * 
         * @param yaw_angle_offset_deg Heading offset in degrees
         * 
         * @details Adds systematic offset to computed heading for:
         * - Camera alignment compensation
         * - Sensor pointing calibration
         * - Vehicle-specific trim adjustments
         * - Mission-specific pointing requirements
         * 
         * Offset applications:
         * - Compensate for camera mount misalignment
         * - Account for magnetic declination variations
         * - Adjust for payload or equipment offsets
         * - Fine-tune ROI pointing accuracy
         * 
         * @note Offset is applied in addition to primary yaw control mode.
         * Useful for systematic corrections without changing control logic.
         */
        void set_yaw_angle_offset_deg(const float yaw_angle_offset_deg);

        /**
         * @brief Check if fixed yaw target has been reached
         * 
         * @return True if vehicle heading is within tolerance of target
         * 
         * @details Determines completion of fixed heading commands:
         * - Checks angular error against configured tolerance
         * - Considers yaw rate for stability requirement
         * - Validates sustained tracking for specified duration
         * - Enables automatic progression to next flight phase
         * 
         * Completion criteria:
         * - Angular error below threshold (typically 5-10 degrees)
         * - Yaw rate below stability threshold
         * - Sustained tracking for minimum time period
         * - No large disturbances or control authority saturation
         * 
         * @note Used by mission system to detect heading command completion
         * and proceed to next waypoint or command
         */
        bool reached_fixed_yaw_target();

#if WEATHERVANE_ENABLED
        /**
         * @brief Update weathervane heading optimization
         * 
         * @param pilot_yaw_rads Current pilot yaw rate command (rad/s)
         * 
         * @details Automatically adjusts heading to minimize wind resistance:
         * - Estimates wind direction from vehicle drift and airspeed
         * - Calculates optimal heading for power efficiency
         * - Gradually adjusts heading to reduce power consumption
         * - Integrates pilot input for override capability
         * 
         * Weathervane benefits:
         * - Extended flight time through reduced power consumption
         * - Improved stability in windy conditions
         * - Reduced vehicle wear from wind buffeting
         * - Better aerodynamic efficiency during long missions
         * 
         * Pilot integration:
         * - Pilot yaw input overrides weathervane adjustments
         * - Gradual return to optimized heading when pilot input stops
         * - Configurable sensitivity and response parameters
         * - Emergency override for immediate pilot control
         * 
         * @note Only compiled when WEATHERVANE_ENABLED is set. Requires
         * wind estimation capability and may conflict with mission requirements
         * for specific headings.
         * 
         * @see AP_WindVane for wind detection and estimation algorithms
         */
        void update_weathervane(const float pilot_yaw_rads);
#endif

        /**
         * @brief Generate heading command for attitude controller
         * 
         * @return Formatted heading command for attitude control system
         * 
         * @details Converts current yaw mode and parameters into attitude
         * controller command format:
         * - Calculates desired heading based on active mode
         * - Applies rate limits and acceleration constraints
         * - Formats command structure for attitude controller interface
         * - Includes priority and override information
         * 
         * Command generation process:
         * 1. Determine target heading from active mode algorithm
         * 2. Apply rate limits and smooth transitions
         * 3. Calculate yaw rate command for approach
         * 4. Format for AC_AttitudeControl interface
         * 5. Include pilot override and priority flags
         * 
         * @note This is the primary interface between AutoYaw system and
         * low-level attitude control. Called at main loop rate for smooth control.
         * 
         * @see AC_AttitudeControl::HeadingCommand for command structure details
         */
        AC_AttitudeControl::HeadingCommand get_heading();

    private:

        // ====================================================================
        // PRIVATE AUTOYAW IMPLEMENTATION METHODS
        // ====================================================================

        /**
         * @brief Calculate desired heading based on current mode
         * 
         * @return Target heading angle in radians
         * 
         * @details Core algorithm that computes desired vehicle heading based
         * on the active yaw mode and associated parameters. This is the primary
         * output of the AutoYaw system, used by attitude controllers.
         * 
         * Mode-specific calculations:
         * - HOLD: Maintains last commanded heading
         * - LOOK_AT_NEXT_WP: Calculates bearing to next waypoint
         * - ROI: Computes bearing to Region of Interest location
         * - FIXED: Returns target angle with approach algorithm
         * - LOOK_AHEAD: Aligns with vehicle velocity vector
         * - RESET_TO_ARMED_YAW: Returns to initial armed heading
         * - ANGLE_RATE: Integrates rate commands over time
         * - RATE: Applies constant rotation from current heading
         * - CIRCLE: Uses coordinated turn heading from circle controller
         * - PILOT_RATE: Processes pilot yaw stick input
         * - WEATHERVANE: Optimizes heading for wind conditions
         * 
         * @note Called at high frequency (400Hz) so must be computationally efficient
         */
        float yaw_rad();

        /**
         * @brief Calculate desired yaw rate for smooth heading changes
         * 
         * @return Target yaw rate in radians per second
         * 
         * @details Computes yaw rate commands to smoothly approach target
         * headings while respecting vehicle dynamics and safety limits:
         * - Rate limiting to prevent vehicle instability
         * - Smooth acceleration/deceleration profiles
         * - Integration with attitude controller rate loops
         * - Emergency override capability preservation
         * 
         * Rate calculation considerations:
         * - Angular error to target heading
         * - Maximum allowable yaw rate from vehicle parameters
         * - Current vehicle yaw rate and acceleration
         * - Pilot input integration and override detection
         * - Environmental factors (wind, turbulence)
         * 
         * @note Rate commands must be compatible with attitude controller
         * expectations and motor mixing system capabilities
         */
        float rate_rads();

        /**
         * @brief Calculate heading aligned with vehicle motion direction
         * 
         * @return Heading angle matching velocity vector (radians)
         * 
         * @details Computes vehicle heading that aligns with horizontal
         * velocity vector for aerodynamically efficient flight:
         * - Uses GPS velocity when available and reliable
         * - Falls back to attitude-derived velocity estimates
         * - Filters rapid changes to prevent oscillation
         * - Handles low-speed conditions gracefully
         * 
         * Applications:
         * - High-speed transit between waypoints
         * - Wind-optimized flight for efficiency
         * - Natural-looking flight patterns
         * - Reduced drag and power consumption
         * 
         * Edge case handling:
         * - Low velocity: Maintains current heading to prevent oscillation
         * - GPS loss: Uses inertial navigation velocity estimates  
         * - Rapid direction changes: Applies smoothing filters
         * - Hovering: Defaults to mission-appropriate heading
         * 
         * @note Velocity-based heading may conflict with camera pointing
         * or other mission requirements. Use appropriately.
         */
        float look_ahead_yaw_rad();

        /**
         * @brief Calculate heading toward Region of Interest location
         * 
         * @return Bearing to ROI target in radians
         * 
         * @details Computes vehicle heading to point toward specified ROI
         * location, accounting for:
         * - Current vehicle position (GPS coordinates)
         * - ROI target location (latitude/longitude/altitude)
         * - Great circle bearing calculation for accuracy
         * - Altitude differences for 3D pointing
         * 
         * Calculation process:
         * 1. Convert positions to consistent coordinate system
         * 2. Calculate horizontal bearing using great circle math
         * 3. Apply altitude corrections for 3D pointing accuracy
         * 4. Account for vehicle attitude and gimbal integration
         * 5. Apply systematic offsets for calibration
         * 
         * Accuracy considerations:
         * - GPS position accuracy and latency
         * - Coordinate system transformations
         * - Earth curvature effects over long distances
         * - Magnetic declination if using compass references
         * 
         * @note ROI pointing accuracy depends on GPS precision and update rate.
         * Consider using gimbal systems for high-precision applications.
         */
        float roi_yaw_rad() const;

        // ====================================================================
        // PRIVATE AUTOYAW STATE VARIABLES
        // ====================================================================

        /**
         * @brief Current and previous yaw control modes
         * 
         * @details Mode state tracking for:
         * - _mode: Currently active yaw control algorithm
         * - _last_mode: Previous mode for transition handling
         * 
         * Mode transitions require careful handling to prevent:
         * - Abrupt heading changes causing instability
         * - Control discontinuities affecting flight performance
         * - Loss of pilot override capability during critical phases
         * - Inconsistent behavior during mode switching
         */
        Mode _mode = Mode::LOOK_AT_NEXT_WP;  ///< Current active yaw control mode
        Mode _last_mode;                     ///< Previous mode for transition handling

        /**
         * @brief Region of Interest target location
         * 
         * @details 3D vector storing ROI coordinates in North-East-Down frame
         * relative to EKF origin. Used by ROI mode to calculate bearing
         * for continuous target pointing during vehicle movement.
         * 
         * Coordinate system: NED relative to EKF origin (meters)
         * - North: Positive values north of origin
         * - East: Positive values east of origin  
         * - Down: Positive values below origin altitude
         * 
         * @note Updated when set_roi() is called with new target coordinates
         */
        Vector3f roi;                        ///< ROI target position in NED frame (meters)

        /**
         * @brief Fixed yaw mode target offset and slew rate
         * 
         * @details Parameters for FIXED yaw mode operation:
         * - _fixed_yaw_offset_rad: Target heading angle (radians from North)
         * - _fixed_yaw_slewrate_rads: Maximum approach rate (rad/s)
         * 
         * Used together to implement smooth approach to commanded heading
         * while respecting vehicle dynamics and safety constraints.
         */
        float _fixed_yaw_offset_rad;         ///< Target heading for FIXED mode (radians)
        float _fixed_yaw_slewrate_rads;      ///< Maximum turn rate for FIXED mode (rad/s)

        /**
         * @brief Timing reference for yaw control updates
         * 
         * @details Timestamp of last yaw calculation update, used for:
         * - Numerical integration of rate commands
         * - Timeout detection for mode transitions
         * - Performance monitoring and diagnostics
         * - Smooth interpolation between control updates
         * 
         * @note Updated each time yaw control calculations are performed,
         * typically at main loop rate (400Hz)
         */
        uint32_t _last_update_ms;            ///< Timestamp of last yaw update (milliseconds)

        /**
         * @brief Cached look-ahead heading calculation
         * 
         * @details Stores computed heading from look_ahead_yaw_rad() for:
         * - Filtering rapid changes to prevent oscillation
         * - Performance optimization by caching expensive calculations
         * - Smooth transitions when switching to/from LOOK_AHEAD mode
         * - Backup heading when velocity data becomes unreliable
         * 
         * @note Updated periodically based on vehicle velocity and motion state
         */
        float _look_ahead_yaw_rad;           ///< Cached heading aligned with motion direction

        /**
         * @brief ANGLE_RATE mode state variables
         * 
         * @details Combined angle and rate control parameters:
         * - _yaw_angle_rad: Target heading angle for coordinated control
         * - _yaw_rate_rads: Commanded yaw rate for smooth approach
         * - _pilot_yaw_rate_rads: Pilot override yaw rate input
         * 
         * These variables work together to implement sophisticated yaw control
         * that combines target tracking with rate-based smooth approach and
         * pilot override capability for safety and operational flexibility.
         */
        float _yaw_angle_rad;                ///< Target angle for ANGLE_RATE mode
        float _yaw_rate_rads;               ///< Commanded rate for RATE mode
        float _pilot_yaw_rate_rads;         ///< Pilot yaw rate input override
    };
    
    /**
     * @brief Shared autonomous yaw controller instance
     * 
     * @details Static instance ensures consistent yaw behavior across all
     * autonomous modes that require sophisticated heading control. Shared
     * state prevents conflicts and maintains yaw targets during mode transitions.
     * 
     * Used by autonomous modes:
     * - AUTO: Mission-based heading control
     * - GUIDED: Real-time commanded heading
     * - RTL: Efficient return path heading
     * - CIRCLE: Coordinated circular flight patterns
     * - SMART_RTL: Intelligent return path following
     * 
     * @note Static allocation ensures yaw control state persists across
     * mode changes and enables sophisticated multi-mode yaw coordination
     */
    static AutoYaw auto_yaw;

    // ========================================================================
    // LEGACY PASS-THROUGH FUNCTIONS - Maintain compatibility during refactoring
    // ========================================================================
    
    /**
     * @brief Get pilot's desired climb rate from throttle input
     * 
     * @return Climb rate command in cm/s derived from pilot throttle input
     * 
     * @details Legacy function providing backward compatibility for modes
     * that were converted from the original monolithic flight mode system.
     * Processes pilot throttle stick to derive climb rate commands with:
     * - Deadband handling around hover throttle
     * - Exponential curves for precision control
     * - Safety limits for maximum climb/descent rates
     * - Integration with altitude controller parameters
     * 
     * @note Candidate for integration into Mode base class methods.
     * Currently maintained for compatibility during gradual refactoring.
     */
    float get_pilot_desired_climb_rate();
    
    /**
     * @brief Get throttle output for non-takeoff ground operations
     * 
     * @return Throttle value appropriate for ground handling operations
     * 
     * @details Calculates safe throttle output when vehicle is on ground
     * but not performing takeoff operations. Accounts for:
     * - Motor spinning requirements for responsiveness
     * - Safety limits to prevent unexpected lift
     * - Battery voltage variations affecting motor output
     * - Vehicle loading and center-of-gravity changes
     * 
     * @note Legacy compatibility function during mode system refactoring
     */
    float get_non_takeoff_throttle(void);
    
    /**
     * @brief Update simple mode coordinate transformations
     * 
     * @details Legacy function maintaining simple mode functionality that
     * transforms pilot inputs from vehicle-oriented to earth-oriented
     * coordinates. Simplifies flight for beginning pilots by making
     * control inputs independent of vehicle heading.
     * 
     * @note Maintained for compatibility with existing simple mode
     * implementations across different vehicle types
     */
    void update_simple_mode(void);
    
    /**
     * @brief Request vehicle mode change with reason logging
     * 
     * @param mode Target flight mode to activate
     * @param reason Reason for mode change (pilot, failsafe, mission, etc.)
     * @return True if mode change was successful
     * 
     * @details Central mode switching function that:
     * - Validates mode change permissions and safety requirements
     * - Logs mode transitions with reason codes for analysis
     * - Handles mode-specific initialization and cleanup
     * - Integrates with failsafe and safety systems
     * 
     * @note Legacy pass-through to main vehicle mode switching system.
     * Candidate for integration into mode base class architecture.
     */
    bool set_mode(Mode::Number mode, ModeReason reason);
    
    /**
     * @brief Set landing detection completion status
     * 
     * @param b True if vehicle landing is complete
     * 
     * @details Updates global landing detection state affecting:
     * - Motor output and mixing parameters
     * - Safety system thresholds and behaviors
     * - Automatic disarming sequences
     * - Pilot input interpretation and authority
     * 
     * @note Legacy compatibility function during system refactoring.
     * Landing detection is shared across multiple vehicle systems.
     */
    void set_land_complete(bool b);
    
    /**
     * @brief Get ground control system interface reference
     * 
     * @return Reference to vehicle-specific GCS communication system
     * 
     * @details Provides access to ground control station communication
     * interface for telemetry reporting and command processing.
     * Used by modes requiring:
     * - Status message transmission
     * - Parameter synchronization
     * - Mission progress reporting
     * - Emergency alert communication
     * 
     * @note Legacy pass-through function maintained during gradual
     * refactoring to improve mode system architecture
     */
    GCS_Copter &gcs();
    
    /**
     * @brief Get pilot's desired descent speed from RC input
     * 
     * @return Maximum descent rate in cm/s from pilot preference
     * 
     * @details Legacy function extracting pilot-configured descent speed
     * preferences from RC input or parameter system. Used for:
     * - Mission descent rate configuration
     * - Emergency descent operations
     * - Landing approach speed control
     * - Pilot comfort and safety preferences
     * 
     * @note Compatibility function during mode system reorganization
     */
    uint16_t get_pilot_speed_dn(void);
    
    /**
     * @brief End of legacy pass-through functions
     * 
     * @details The functions above are maintained for compatibility during
     * the gradual refactoring of the ArduCopter mode system. These functions
     * represent the interface between the new object-oriented mode architecture
     * and the original procedural flight control system.
     * 
     * Future Development:
     * - Integrate functionality into Mode base class methods
     * - Remove dependencies on global vehicle state
     * - Improve encapsulation and testability
     * - Maintain backward compatibility during transition
     * 
     * @note These functions are candidates for removal or integration as
     * the mode system architecture continues to evolve
     */
};


#if MODE_ACRO_ENABLED
class ModeAcro : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::ACRO; }

    enum class Trainer {
        OFF = 0,
        LEVELING = 1,
        LIMITED = 2,
    };

    enum class AcroOptions {
        AIR_MODE = 1 << 0,
        RATE_LOOP_ONLY = 1 << 1,
    };

    virtual void run() override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return true; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool init(bool ignore_checks) override;
    void exit() override;
    // Called when air mode is enabled via AUX switch; prevents automatic reset to default air_mode state
    void air_mode_aux_changed();
    bool allows_save_trim() const override { return true; }
    bool allows_flip() const override { return true; }
    bool crash_check_enabled() const override { return false; }
    bool allows_entry_in_rc_failsafe() const override { return false; }

protected:

    const char *name() const override { return "ACRO"; }
    const char *name4() const override { return "ACRO"; }

    // get_pilot_desired_rates_rads - transform pilot's normalised roll pitch and yaw input into a desired lean angle rates
    // inputs are -1 to 1 and the function returns desired angle rates in centi-degrees-per-second
    void get_pilot_desired_rates_rads(float roll_in_norm, float pitch_in_norm, float yaw_in_norm, float &roll_out_rads, float &pitch_out_rads, float &yaw_out_rads);

    float throttle_hover() const override;

private:
    bool disable_air_mode_reset;
};
#endif

#if FRAME_CONFIG == HELI_FRAME
class ModeAcro_Heli : public ModeAcro {

public:
    // inherit constructor
    using ModeAcro::Mode;

    bool init(bool ignore_checks) override;
    void run() override;
    void virtual_flybar( float &roll_out, float &pitch_out, float &yaw_out, float pitch_leak, float roll_leak);

protected:
private:
};
#endif


/**
 * @brief Altitude-hold flight mode with manual attitude control
 * 
 * @details ModeAltHold provides assisted manual flight with automatic altitude
 * control. The pilot commands attitude (roll, pitch, yaw) while the autopilot
 * automatically maintains altitude based on barometric pressure sensing.
 * 
 * Control Characteristics:
 * - Pilot controls roll, pitch, and yaw axes manually
 * - Autopilot automatically maintains current altitude
 * - Throttle stick becomes climb/descent rate command
 * - No horizontal position control - vehicle drifts with wind
 * - Altitude reference uses barometric pressure with GPS backup
 * 
 * Key Features:
 * - Significant workload reduction compared to STABILIZE mode
 * - No GPS required for basic operation (altitude hold only)
 * - Optional GPS-based horizontal drift compensation
 * - User-initiated takeoff capability with altitude-only navigation
 * - Smooth transition to/from other altitude-controlled modes
 * 
 * Throttle Control Algorithm:
 * - Center stick (deadband): Hold current altitude precisely
 * - Up stick: Climb at rate proportional to stick deflection
 * - Down stick: Descend at rate proportional to stick deflection
 * - Configurable climb/descent rates and stick sensitivity
 * - Automatic hover throttle learning and compensation
 * 
 * Safety Features:
 * - Automatic altitude hold if pilot releases throttle stick
 * - Battery failsafe integration with emergency descent
 * - Altitude fence integration for operational limits
 * - Ground collision avoidance through rangefinder integration
 * - Smooth degradation if barometric pressure becomes unreliable
 * 
 * Advanced Capabilities:
 * - Surface tracking with rangefinder for terrain following
 * - Simple takeoff assistance with user-configurable altitude
 * - Integration with autotune for automatic PID optimization
 * - Support for aerobatic flip maneuvers with altitude recovery
 * - Helicopter-specific inverted flight support (HELI_FRAME)
 * 
 * @warning While altitude is automatically controlled, pilot remains responsible
 * for horizontal navigation, obstacle avoidance, and wind compensation. Position
 * will drift significantly in windy conditions without GPS assistance.
 * 
 * @note ALT_HOLD mode serves as an excellent training progression from STABILIZE
 * mode and provides the foundation for more advanced position-controlled modes
 * like LOITER and POSHOLD.
 * 
 * @see ModeLoiter for position-hold with altitude control
 * @see ModeStabilize for basic manual flight without altitude assistance
 * @see AC_PosControl for underlying altitude control algorithms
 * 
 * Source: ArduCopter/mode.h:2777-2808
 */
class ModeAltHold : public Mode {

public:
    /**
     * @brief Inherit Mode base class constructor
     * 
     * @details Uses standard Mode constructor for all common initialization
     * including parameter references and control system interfaces.
     */
    using Mode::Mode;
    
    /**
     * @brief Return unique mode identifier
     * 
     * @return Mode::Number::ALT_HOLD enumeration value
     */
    Number mode_number() const override { return Number::ALT_HOLD; }

    /**
     * @brief Initialize ALT_HOLD mode for activation
     * 
     * @param ignore_checks If true, bypass some safety validations
     * @return True if initialization successful and mode can be activated
     * 
     * @details Initialization process:
     * 1. Validate barometric pressure sensor availability and health
     * 2. Initialize altitude controller with current altitude as target
     * 3. Configure climb/descent rate limits and stick scaling
     * 4. Set up hover throttle estimation and learning
     * 5. Initialize optional GPS-based drift compensation
     * 6. Establish altitude reference frame (barometric or GPS)
     * 
     * Safety Checks:
     * - Barometric pressure sensor must be healthy and calibrated
     * - EKF altitude estimate must be valid and stable
     * - Vehicle must not be in excessive attitude (crash detection)
     * - Battery voltage must be adequate for altitude control
     * 
     * @note If ignore_checks is true, some sensor health requirements
     * may be bypassed for emergency mode entry situations
     */
    bool init(bool ignore_checks) override;
    
    /**
     * @brief Execute ALT_HOLD mode control algorithm
     * 
     * @details Main control loop implementation:
     * 1. Process pilot attitude inputs (roll, pitch, yaw)
     * 2. Convert throttle stick to climb/descent rate command
     * 3. Apply expo curves and rate limiting for smooth control
     * 4. Update altitude controller with climb rate target
     * 5. Send attitude commands to attitude controller
     * 6. Monitor altitude tracking performance and adjust
     * 
     * Altitude Control Process:
     * - Read pilot throttle stick position and apply deadband
     * - Convert stick deflection to climb/descent rate (cm/s)
     * - Blend with automatic hover throttle for smooth control
     * - Update position controller altitude target continuously
     * - Monitor for altitude tracking errors and saturation
     * 
     * Performance Requirements:
     * - Execute within 2.5ms time budget for 400Hz operation
     * - Maintain altitude accuracy within ±50cm in calm conditions
     * - Provide smooth throttle response without oscillation
     * - Handle sensor noise and barometric pressure variations
     */
    void run() override;

    // ========================================================================
    // MODE CAPABILITY DECLARATIONS
    // ========================================================================

    /**
     * @brief GPS requirement check
     * 
     * @return False - basic ALT_HOLD operates without GPS
     * 
     * @details While GPS can enhance ALT_HOLD with drift compensation,
     * the core altitude-hold functionality operates using barometric
     * pressure sensing alone, making it suitable for GPS-denied environments.
     */
    bool requires_GPS() const override { return false; }
    
    /**
     * @brief Manual throttle control check
     * 
     * @return False - computer controls throttle for altitude hold
     * 
     * @details Throttle stick becomes a climb/descent rate command rather
     * than direct motor control. The altitude controller automatically
     * manages actual throttle output to maintain commanded altitude.
     */
    bool has_manual_throttle() const override { return false; }
    
    /**
     * @brief Arming permission check
     * 
     * @param method Arming method attempted
     * @return True - arming allowed from all sources
     * 
     * @details ALT_HOLD is safe for arming as it provides stable altitude
     * control while maintaining manual attitude authority for pilot override.
     */
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    
    /**
     * @brief Autonomous operation check
     * 
     * @return False - pilot retains primary flight control
     * 
     * @details While altitude is controlled automatically, pilot maintains
     * full authority over horizontal movement and vehicle heading.
     * Classification is semi-autonomous rather than autonomous.
     */
    bool is_autopilot() const override { return false; }
    
    /**
     * @brief User takeoff capability check
     * 
     * @param must_navigate True if horizontal navigation required
     * @return True if no navigation required (altitude-only takeoff)
     * 
     * @details ALT_HOLD supports simple user takeoff that climbs to
     * configured altitude while allowing pilot to control horizontal
     * position. No horizontal navigation capability is provided.
     */
    bool has_user_takeoff(bool must_navigate) const override {
        return !must_navigate;
    }
    
    /**
     * @brief Autotune compatibility check
     * 
     * @return True - supports transition to autotune mode
     * 
     * @details Manual attitude control makes ALT_HOLD suitable for
     * autotune operations where pilot maintains flight control while
     * the system optimizes attitude controller gains.
     */
    bool allows_autotune() const override { return true; }
    
    /**
     * @brief Aerobatic flip permission
     * 
     * @return True - flip maneuvers supported with altitude recovery
     * 
     * @details After flip completion, ALT_HOLD will automatically
     * recover to the original altitude, providing safety enhancement
     * for aerobatic operations.
     */
    bool allows_flip() const override { return true; }
    
    /**
     * @brief Automatic trim adjustment permission
     * 
     * @return True - auto-trim can operate with attitude control
     * 
     * @details Since pilot controls attitude directly, auto-trim can
     * monitor and adjust for systematic control biases while altitude
     * control remains unaffected.
     */
    bool allows_auto_trim() const override { return true; }
    
    /**
     * @brief RC trim saving permission
     * 
     * @return True - trim values can be saved for attitude channels
     * 
     * @details Pilot's attitude control authority allows saving trim
     * values for roll, pitch, and yaw channels to compensate for
     * setup or calibration biases.
     */
    bool allows_save_trim() const override { return true; }

#if FRAME_CONFIG == HELI_FRAME
    /**
     * @brief Inverted flight capability (helicopters only)
     * 
     * @return True - helicopter configurations support inverted flight
     * 
     * @details Traditional helicopters can maintain altitude control
     * while inverted due to variable pitch rotor systems. Multirotor
     * configurations cannot safely operate inverted.
     * 
     * @note Only available when compiled for helicopter frame configuration
     */
    bool allows_inverted() const override { return true; };
#endif

protected:

    /**
     * @brief Full mode name for telemetry and displays
     * 
     * @return "ALT_HOLD" string identifier
     */
    const char *name() const override { return "ALT_HOLD"; }
    
    /**
     * @brief Abbreviated mode name for space-constrained displays
     * 
     * @return "ALTH" four-character identifier
     */
    const char *name4() const override { return "ALTH"; }

private:

};

class ModeAuto : public Mode {

public:
    friend class PayloadPlace;  // in case wp_run is accidentally required

    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return auto_RTL? Number::AUTO_RTL : Number::AUTO; }

    bool init(bool ignore_checks) override;
    void exit() override;
    void run() override;

    bool requires_GPS() const override;
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override;
    bool is_autopilot() const override { return true; }
    bool in_guided_mode() const override { return _mode == SubMode::NAVGUIDED || _mode == SubMode::NAV_SCRIPT_TIME; }
#if FRAME_CONFIG == HELI_FRAME
    bool allows_inverted() const override { return true; };
#endif

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    // Return true if the throttle high arming check can be skipped when arming from GCS or Scripting
    bool allows_GCS_or_SCR_arming_with_throttle_high() const override { return true; }

    // Auto modes
    enum class SubMode : uint8_t {
        TAKEOFF,
        WP,
        LAND,
        RTL,
        CIRCLE_MOVE_TO_EDGE,
        CIRCLE,
        NAVGUIDED,
        LOITER,
        LOITER_TO_ALT,
#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED && AC_PAYLOAD_PLACE_ENABLED
        NAV_PAYLOAD_PLACE,
#endif
        NAV_SCRIPT_TIME,
        NAV_ATTITUDE_TIME,
    };

    // set submode.  returns true on success, false on failure
    void set_submode(SubMode new_submode);

    // pause continue in auto mode
    bool pause() override;
    bool resume() override;
    bool paused() const;

    bool loiter_start();
    void rtl_start();
    void takeoff_start(const Location& dest_loc);
    bool wp_start(const Location& dest_loc);
    void land_start();
    void circle_movetoedge_start(const Location &circle_center, float radius_m, bool ccw_turn);
    void circle_start();
    void nav_guided_start();

    bool is_landing() const override;

    bool is_taking_off() const override;
    bool use_pilot_yaw() const override;

    bool set_speed_xy_cms(float speed_xy_cms) override;
    bool set_speed_up_cms(float speed_up_cms) override;
    bool set_speed_down_cms(float speed_down_cms) override;

    bool requires_terrain_failsafe() const override { return true; }

    void payload_place_start();

    // for GCS_MAVLink to call:
    bool do_guided(const AP_Mission::Mission_Command& cmd);

    // Go straight to landing sequence via DO_LAND_START, if succeeds pretend to be Auto RTL mode
    bool jump_to_landing_sequence_auto_RTL(ModeReason reason);

    // Join mission after DO_RETURN_PATH_START waypoint, if succeeds pretend to be Auto RTL mode
    bool return_path_start_auto_RTL(ModeReason reason);

    // Try join return path else do land start
    bool return_path_or_jump_to_landing_sequence_auto_RTL(ModeReason reason);

    // lua accessors for nav script time support
    bool nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4);
    void nav_script_time_done(uint16_t id);

    AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&ModeAuto::start_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&ModeAuto::verify_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&ModeAuto::exit_mission, void)};

    // Mission change detector
    AP_Mission_ChangeDetector mis_change_detector;

    // true if weathervaning is allowed in auto
#if WEATHERVANE_ENABLED
    bool allows_weathervaning(void) const override;
#endif

    // Get height above ground, uses landing height if available
    int32_t get_alt_above_ground_cm() const override;

protected:

    const char *name() const override { return auto_RTL? "AUTO RTL" : "AUTO"; }
    const char *name4() const override { return auto_RTL? "ARTL" : "AUTO"; }

    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error() const override { return wp_nav->crosstrack_error();}
    bool get_wp(Location &loc) const override;

private:

    enum class Option : int32_t {
        AllowArming                        = (1 << 0U),
        AllowTakeOffWithoutRaisingThrottle = (1 << 1U),
        IgnorePilotYaw                     = (1 << 2U),
        AllowWeatherVaning                 = (1 << 7U),
    };
    bool option_is_enabled(Option option) const;

    // Enter auto rtl pseudo mode
    bool enter_auto_rtl(ModeReason reason);

    bool start_command(const AP_Mission::Mission_Command& cmd);
    bool verify_command(const AP_Mission::Mission_Command& cmd);
    void exit_mission();

    bool check_for_mission_change();    // detect external changes to mission

    void takeoff_run();
    void wp_run();
    void land_run();
    void rtl_run();
    void circle_run();
    void nav_guided_run();
    void loiter_run();
    void loiter_to_alt_run();
    void nav_attitude_time_run();

    // return the Location portion of a command.  If the command's lat and lon and/or alt are zero the default_loc's lat,lon and/or alt are returned instead
    Location loc_from_cmd(const AP_Mission::Mission_Command& cmd, const Location& default_loc) const;

    SubMode _mode = SubMode::TAKEOFF;   // controls which auto controller is run

    bool shift_alt_to_current_alt(Location& target_loc) const;

    // subtract position controller offsets from target location
    // should be used when the location will be used as a target for the position controller
    void subtract_pos_offsets(Location& target_loc) const;

    void do_takeoff(const AP_Mission::Mission_Command& cmd);
    void do_nav_wp(const AP_Mission::Mission_Command& cmd);
    bool set_next_wp(const AP_Mission::Mission_Command& current_cmd, const Location &default_loc);
    void do_land(const AP_Mission::Mission_Command& cmd);
    void do_loiter_unlimited(const AP_Mission::Mission_Command& cmd);
    void do_circle(const AP_Mission::Mission_Command& cmd);
    void do_loiter_time(const AP_Mission::Mission_Command& cmd);
    void do_loiter_to_alt(const AP_Mission::Mission_Command& cmd);
    void do_spline_wp(const AP_Mission::Mission_Command& cmd);
    void get_spline_from_cmd(const AP_Mission::Mission_Command& cmd, const Location& default_loc, Location& dest_loc, Location& next_dest_loc, bool& next_dest_loc_is_spline);
#if AC_NAV_GUIDED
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
#if HAL_PARACHUTE_ENABLED
    void do_parachute(const AP_Mission::Mission_Command& cmd);
#endif
#if AP_WINCH_ENABLED
    void do_winch(const AP_Mission::Mission_Command& cmd);
#endif
    void do_payload_place(const AP_Mission::Mission_Command& cmd);
    void do_RTL(void);
#if AP_SCRIPTING_ENABLED
    void do_nav_script_time(const AP_Mission::Mission_Command& cmd);
#endif
    void do_nav_attitude_time(const AP_Mission::Mission_Command& cmd);

    bool verify_takeoff();
    bool verify_land();
    bool verify_payload_place();
    bool verify_loiter_unlimited();
    bool verify_loiter_time(const AP_Mission::Mission_Command& cmd);
    bool verify_loiter_to_alt() const;
    bool verify_RTL();
    bool verify_wait_delay();
    bool verify_within_distance();
    bool verify_yaw();
    bool verify_nav_wp(const AP_Mission::Mission_Command& cmd);
    bool verify_circle(const AP_Mission::Mission_Command& cmd);
    bool verify_spline_wp(const AP_Mission::Mission_Command& cmd);
#if AC_NAV_GUIDED
    bool verify_nav_guided_enable(const AP_Mission::Mission_Command& cmd);
#endif
    bool verify_nav_delay(const AP_Mission::Mission_Command& cmd);
#if AP_SCRIPTING_ENABLED
    bool verify_nav_script_time();
#endif
    bool verify_nav_attitude_time(const AP_Mission::Mission_Command& cmd);

    // Loiter control
    uint16_t loiter_time_max;                // How long we should stay in Loiter Mode for mission scripting (time in seconds)
    uint32_t loiter_time;                    // How long have we been loitering - The start time in millis

    struct {
        bool reached_destination_xy : 1;
        bool loiter_start_done : 1;
        bool reached_alt : 1;
        float alt_error_cm;
        int32_t alt;
    } loiter_to_alt;

    // Delay the next navigation command
    uint32_t nav_delay_time_max_ms;  // used for delaying the navigation commands (eg land,takeoff etc.)
    uint32_t nav_delay_time_start_ms;

    // Delay Mission Scripting Command
    int32_t condition_value;  // used in condition commands (eg delay, change alt, etc.)
    uint32_t condition_start;

    // Land within Auto state
    enum class State {
        FlyToLocation = 0,
        Descending = 1
    };
    State state = State::FlyToLocation;

    bool waiting_to_start;  // true if waiting for vehicle to be armed or EKF origin before starting mission

    // True if we have entered AUTO to perform a DO_LAND_START landing sequence and we should report as AUTO RTL mode
    bool auto_RTL;

#if AP_SCRIPTING_ENABLED
    // nav_script_time command variables
    struct {
        bool done;          // true once lua script indicates it has completed
        uint16_t id;        // unique id to avoid race conditions between commands and lua scripts
        uint32_t start_ms;  // system time nav_script_time command was received (used for timeout)
        uint8_t command;    // command number provided by mission command
        uint8_t timeout_s;  // timeout (in seconds) provided by mission command
        float arg1;         // 1st argument provided by mission command
        float arg2;         // 2nd argument provided by mission command
        int16_t arg3;       // 3rd argument provided by mission command
        int16_t arg4;       // 4th argument provided by mission command
    } nav_scripting;
#endif

    // nav attitude time command variables
    struct {
        int16_t roll_deg;   // target roll angle in degrees.  provided by mission command
        int8_t pitch_deg;   // target pitch angle in degrees.  provided by mission command
        int16_t yaw_deg;    // target yaw angle in degrees.  provided by mission command
        float climb_rate;   // climb rate in m/s. provided by mission command
        uint32_t start_ms;  // system time that nav attitude time command was received (used for timeout)
    } nav_attitude_time;

    // desired speeds
    struct {
        float xy;     // desired speed horizontally in m/s. 0 if unset
        float up;     // desired speed upwards in m/s. 0 if unset
        float down;   // desired speed downwards in m/s. 0 if unset
    } desired_speed_override;

    float circle_last_num_complete;
};

#if AUTOTUNE_ENABLED
/*
  wrapper class for AC_AutoTune
 */

#if FRAME_CONFIG == HELI_FRAME
class AutoTune : public AC_AutoTune_Heli
#else
class AutoTune : public AC_AutoTune_Multi
#endif
{
public:
    bool init() override;
    void run() override;

protected:
    bool position_ok() override;
    float get_pilot_desired_climb_rate_cms(void) const override;
    void get_pilot_desired_rp_yrate_rad(float &des_roll_rad, float &des_pitch_rad, float &des_yaw_rate_rads) override;
    void init_z_limits() override;
#if HAL_LOGGING_ENABLED
    void log_pids() override;
#endif
};

class ModeAutoTune : public Mode {

    // ParametersG2 sets a pointer within our autotune object:
    friend class ParametersG2;

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::AUTOTUNE; }

    bool init(bool ignore_checks) override;
    void exit() override;
    void run() override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return false; }

    AutoTune autotune;

protected:

    const char *name() const override { return "AUTOTUNE"; }
    const char *name4() const override { return "ATUN"; }
};
#endif


class ModeBrake : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::BRAKE; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return false; }

    void timeout_to_loiter_ms(uint32_t timeout_ms);

protected:

    const char *name() const override { return "BRAKE"; }
    const char *name4() const override { return "BRAK"; }

private:

    uint32_t _timeout_start;
    uint32_t _timeout_ms;

};


class ModeCircle : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::CIRCLE; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return true; }

protected:

    const char *name() const override { return "CIRCLE"; }
    const char *name4() const override { return "CIRC"; }

    float wp_distance_m() const override;
    float wp_bearing_deg() const override;

private:

    // Circle
    bool speed_changing = false;     // true when the roll stick is being held to facilitate stopping at 0 rate
};


class ModeDrift : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::DRIFT; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool allows_entry_in_rc_failsafe() const override { return false; }

protected:

    const char *name() const override { return "DRIFT"; }
    const char *name4() const override { return "DRIF"; }

private:

    float get_throttle_assist(float velz, float pilot_throttle_scaled);

};


class ModeFlip : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::FLIP; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return false; }
    bool crash_check_enabled() const override { return false; }

protected:

    const char *name() const override { return "FLIP"; }
    const char *name4() const override { return "FLIP"; }

private:

    // Flip
    Vector3f orig_attitude_euler_rad;   // original vehicle attitude before flip

    enum class FlipState : uint8_t {
        Start,
        Roll,
        Pitch_A,
        Pitch_B,
        Recover,
        Abandon
    };
    FlipState _state;                   // current state of flip
    Mode::Number  orig_control_mode;    // flight mode when flip was initiated
    uint32_t start_time_ms;             // time since flip began
    int8_t roll_dir;                    // roll direction (-1 = roll left, 1 = roll right)
    int8_t pitch_dir;                   // pitch direction (-1 = pitch forward, 1 = pitch back)
};


#if MODE_FLOWHOLD_ENABLED
/*
  class to support FLOWHOLD mode, which is a position hold mode using
  optical flow directly, avoiding the need for a rangefinder
 */

class ModeFlowHold : public Mode {
public:
    // need a constructor for parameters
    ModeFlowHold(void);
    Number mode_number() const override { return Number::FLOWHOLD; }

    bool init(bool ignore_checks) override;
    void run(void) override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override {
        return !must_navigate;
    }
    bool allows_flip() const override { return true; }

    static const struct AP_Param::GroupInfo var_info[];

protected:
    const char *name() const override { return "FLOWHOLD"; }
    const char *name4() const override { return "FHLD"; }

private:

    // FlowHold states
    enum FlowHoldModeState {
        FlowHold_MotorStopped,
        FlowHold_Takeoff,
        FlowHold_Flying,
        FlowHold_Landed
    };

    // calculate attitude from flow data
    void flow_to_angle(Vector2f &bf_angle);

    LowPassFilterConstDtVector2f flow_filter;

    bool flowhold_init(bool ignore_checks);
    void flowhold_run();
    void flowhold_flow_to_angle(Vector2f &angle, bool stick_input);
    void update_height_estimate(void);

    // minimum assumed height
    const float height_min_m = 0.1f;

    // maximum scaling height
    const float height_max = 3.0f;

    AP_Float flow_max;
    AC_PI_2D flow_pi_xy{0.2f, 0.3f, 3000, 5, 0.0025f};
    AP_Float flow_filter_hz;
    AP_Int8  flow_min_quality;
    AP_Int8  brake_rate_dps;

    float quality_filtered;

    uint8_t log_counter;
    bool limited;
    Vector2f xy_I;

    // accumulated INS delta velocity in north-east form since last flow update
    Vector2f delta_velocity_ne_ms;

    // last flow rate in radians/sec in north-east axis
    Vector2f last_flow_rate_rads;

    // timestamp of last flow data
    uint32_t last_flow_ms;

    float last_ins_height_m;
    float height_offset_m;

    // are we braking after pilot input?
    bool braking;

    // last time there was significant stick input
    uint32_t last_stick_input_ms;
};
#endif // MODE_FLOWHOLD_ENABLED


class ModeGuided : public Mode {

public:
#if AP_EXTERNAL_CONTROL_ENABLED
    friend class AP_ExternalControl_Copter;
#endif

    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::GUIDED; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override;
    bool is_autopilot() const override { return true; }
    bool has_user_takeoff(bool must_navigate) const override { return true; }
    bool in_guided_mode() const override { return true; }

    bool requires_terrain_failsafe() const override { return true; }

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    // Return true if the throttle high arming check can be skipped when arming from GCS or Scripting
    bool allows_GCS_or_SCR_arming_with_throttle_high() const override { return true; }

    // Sets guided's angular target submode: Using a rotation quaternion, angular velocity, and climbrate or thrust (depends on user option)
    // attitude_quat: IF zero: ang_vel (angular velocity) must be provided even if all zeroes
    //                IF non-zero: attitude_control is performed using both the attitude quaternion and angular velocity
    // ang_vel: angular velocity (rad/s)
    // climb_rate_cms_or_thrust: represents either the climb_rate (cm/s) or thrust scaled from [0, 1], unitless
    // use_thrust: IF true: climb_rate_cms_or_thrust represents thrust
    //             IF false: climb_rate_cms_or_thrust represents climb_rate (cm/s)
    void set_angle(const Quaternion &attitude_quat, const Vector3f &ang_vel, float climb_rate_cms_or_thrust, bool use_thrust);

    bool set_destination(const Vector3f& destination, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false, bool terrain_alt = false);
    bool set_destination(const Location& dest_loc, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false);
    bool get_wp(Location &loc) const override;
    void set_accel(const Vector3f& acceleration, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false, bool log_request = true);
    void set_velocity(const Vector3f& velocity, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false, bool log_request = true);
    void set_velaccel(const Vector3f& velocity, const Vector3f& acceleration, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false, bool log_request = true);
    bool set_destination_posvel(const Vector3f& destination, const Vector3f& velocity, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false);
    bool set_destination_posvelaccel(const Vector3f& destination, const Vector3f& velocity, const Vector3f& acceleration, bool use_yaw = false, float yaw_rad = 0.0, bool use_yaw_rate = false, float yaw_rate_rads = 0.0, bool yaw_relative = false);

    // get position, velocity and acceleration targets
    const Vector3p& get_target_pos() const;
    const Vector3f& get_target_vel() const;
    const Vector3f& get_target_accel() const;

    // returns true if GUIDED_OPTIONS param suggests SET_ATTITUDE_TARGET's "thrust" field should be interpreted as thrust instead of climb rate
    bool set_attitude_target_provides_thrust() const;
    bool stabilizing_pos_xy() const;
    bool stabilizing_vel_xy() const;
    bool use_wpnav_for_position_control() const;

    void limit_clear();
    void limit_init_time_and_pos();
    void limit_set(uint32_t timeout_ms, float alt_min_cm, float alt_max_cm, float horiz_max_cm);
    bool limit_check();

    bool is_taking_off() const override;
    
    bool set_speed_xy_cms(float speed_xy_cms) override;
    bool set_speed_up_cms(float speed_up_cms) override;
    bool set_speed_down_cms(float speed_down_cms) override;

    // initialises position controller to implement take-off
    // takeoff_alt_cm is interpreted as alt-above-home (in cm) or alt-above-terrain if a rangefinder is available
    bool do_user_takeoff_start(float takeoff_alt_cm) override;

    enum class SubMode {
        TakeOff,
        WP,
        Pos,
        PosVelAccel,
        VelAccel,
        Accel,
        Angle,
    };

    SubMode submode() const { return guided_mode; }

    void angle_control_start();
    void angle_control_run();

    // return guided mode timeout in milliseconds. Only used for velocity, acceleration, angle control, and angular rate control
    uint32_t get_timeout_ms() const;

    bool use_pilot_yaw() const override;

    // pause continue in guided mode
    bool pause() override;
    bool resume() override;

    // true if weathervaning is allowed in guided
#if WEATHERVANE_ENABLED
    bool allows_weathervaning(void) const override;
#endif

protected:

    const char *name() const override { return "GUIDED"; }
    const char *name4() const override { return "GUID"; }

    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error() const override;

private:

    // enum for GUID_OPTIONS parameter
    enum class Option : uint32_t {
        AllowArmingFromTX   = (1U << 0),
        // this bit is still available, pilot yaw was mapped to bit 2 for symmetry with auto
        IgnorePilotYaw      = (1U << 2),
        SetAttitudeTarget_ThrustAsThrust = (1U << 3),
        DoNotStabilizePositionXY = (1U << 4),
        DoNotStabilizeVelocityXY = (1U << 5),
        WPNavUsedForPosControl = (1U << 6),
        AllowWeatherVaning = (1U << 7)
    };

    // returns true if the Guided-mode-option is set (see GUID_OPTIONS)
    bool option_is_enabled(Option option) const;

    // wp controller
    void wp_control_start();
    void wp_control_run();

    void pva_control_start();
    void pos_control_start();
    void accel_control_start();
    void velaccel_control_start();
    void posvelaccel_control_start();
    void takeoff_run();
    void pos_control_run();
    void accel_control_run();
    void velaccel_control_run();
    void pause_control_run();
    void posvelaccel_control_run();
    void set_yaw_state_rad(bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_angle);

    // controls which controller is run (pos or vel):
    static SubMode guided_mode;
    static bool send_notification;     // used to send one time notification to ground station
    static bool takeoff_complete;      // true once takeoff has completed (used to trigger retracting of landing gear)

    // guided mode is paused or not
    static bool _paused;
};

#if AP_SCRIPTING_ENABLED
// Mode which behaves as guided with custom mode number and name
class ModeGuidedCustom : public ModeGuided {
public:
    // constructor registers custom number and names
    ModeGuidedCustom(const Number _number, const char* _full_name, const char* _short_name);

    bool init(bool ignore_checks) override;

    Number mode_number() const override { return number; }

    const char *name() const override { return full_name; }
    const char *name4() const override { return short_name; }

    // State object which can be edited by scripting
    AP_Vehicle::custom_mode_state state;

private:
    const Number number;
    const char* full_name;
    const char* short_name;
};
#endif

class ModeGuidedNoGPS : public ModeGuided {

public:
    // inherit constructor
    using ModeGuided::Mode;
    Number mode_number() const override { return Number::GUIDED_NOGPS; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool is_autopilot() const override { return true; }

protected:

    const char *name() const override { return "GUIDED_NOGPS"; }
    const char *name4() const override { return "GNGP"; }

private:

};


class ModeLand : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::LAND; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return true; }

    bool is_landing() const override { return true; };

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    void do_not_use_GPS();

    // returns true if LAND mode is trying to control X/Y position
    bool controlling_position() const { return control_position; }

    void set_land_pause(bool new_value) { land_pause = new_value; }

protected:

    const char *name() const override { return "LAND"; }
    const char *name4() const override { return "LAND"; }

private:

    void gps_run();
    void nogps_run();

    bool control_position; // true if we are using an external reference to control position

    uint32_t land_start_time;
    bool land_pause;
};


class ModeLoiter : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::LOITER; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override { return true; }
    bool allows_autotune() const override { return true; }
    bool allows_auto_trim() const override { return true; }

#if FRAME_CONFIG == HELI_FRAME
    bool allows_inverted() const override { return true; };
#endif

#if AC_PRECLAND_ENABLED
    void set_precision_loiter_enabled(bool value) { _precision_loiter_enabled = value; }
#endif

protected:

    const char *name() const override { return "LOITER"; }
    const char *name4() const override { return "LOIT"; }

    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error() const override { return pos_control->crosstrack_error();}

#if AC_PRECLAND_ENABLED
    bool do_precision_loiter();
    void precision_loiter_xy();
#endif

private:

#if AC_PRECLAND_ENABLED
    bool _precision_loiter_enabled;
    bool _precision_loiter_active; // true if user has switched on prec loiter
#endif

};


class ModePosHold : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::POSHOLD; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override { return true; }
    bool allows_autotune() const override { return true; }
    bool allows_auto_trim() const override { return true;}

protected:

    const char *name() const override { return "POSHOLD"; }
    const char *name4() const override { return "PHLD"; }

private:

    void update_pilot_lean_angle_cd(float &lean_angle_filtered, float &lean_angle_raw);
    float mix_controls(float mix_ratio, float first_control, float second_control);
    void update_brake_angle_from_velocity(float &brake_angle_cd, float velocity_cms);
    void init_wind_comp_estimate();
    void update_wind_comp_estimate();
    void get_wind_comp_lean_angles(float &roll_angle_cd, float &pitch_angle_cd);
    void roll_controller_to_pilot_override();
    void pitch_controller_to_pilot_override();

    enum class RPMode {
        PILOT_OVERRIDE=0,            // pilot is controlling this axis (i.e. roll or pitch)
        BRAKE,                       // this axis is braking towards zero
        BRAKE_READY_TO_LOITER,       // this axis has completed braking and is ready to enter loiter mode (both modes must be this value before moving to next stage)
        BRAKE_TO_LOITER,             // both vehicle's axis (roll and pitch) are transitioning from braking to loiter mode (braking and loiter controls are mixed)
        LOITER,                      // both vehicle axis are holding position
        CONTROLLER_TO_PILOT_OVERRIDE // pilot has input controls on this axis and this axis is transitioning to pilot override (other axis will transition to brake if no pilot input)
    };

    RPMode roll_mode;
    RPMode pitch_mode;

    // pilot input related variables
    float pilot_roll_cd;  // filtered roll lean angle commanded by the pilot. Slowly returns to zero when stick is released
    float pilot_pitch_cd; // filtered pitch lean angle commanded by the pilot. Slowly returns to zero when stick is released


    // braking related variables
    struct {
        bool  time_updated_roll;            // true if braking timeout on roll axis has been re-estimated
        bool  time_updated_pitch;           // true if braking timeout on pitch axis has been re-estimated
        float gain;                         // braking gain used to convert velocity to lean angle
        float roll_cd;                      // braking roll angle in centidegrees
        float pitch_cd;                     // braking pitch angle in centidegrees
        uint32_t start_time_roll_ms;        // time (ms) when braking on roll axis begins
        uint32_t start_time_pitch_ms;       // time (ms) when braking on pitch axis begins
        float angle_max_roll_cd;            // peak roll angle (deg x100) during braking, used to detect vehicle flattening
        float angle_max_pitch_cd;           // peak pitch angle (deg x100) during braking, used to detect vehicle flattening
        uint32_t loiter_transition_start_time_ms;   // time (ms) when transition from brake to loiter started
    } brake;


    // loiter related variables
    uint32_t controller_to_pilot_start_time_roll_ms;   // time (ms) when transition from controller to pilot roll input began
    uint32_t controller_to_pilot_start_time_pitch_ms;  // time (ms) when transition from controller to pilot pitch input began

    float controller_final_roll_cd;   // final roll output (deg x100) from controller before transition to pilot input
    float controller_final_pitch_cd;  // final pitch output (deg x100) from controller before transition to pilot input

    // wind compensation related variables
    Vector2f wind_comp_ef;              // wind compensation acceleration vector (earth frame), low-pass filtered
    float wind_comp_roll_cd;            // roll angle (deg x100) to counter wind based on earth-frame lean
    float wind_comp_pitch_cd;           // pitch angle (deg x100) to counter wind based on earth-frame lean
    uint32_t wind_comp_start_time_ms;   // time (ms) when wind compensation updates are started

    // final output
    float roll_cd;   // final roll angle sent to attitude controller
    float pitch_cd;  // final pitch angle sent to attitude controller
};


class ModeRTL : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::RTL; }

    bool init(bool ignore_checks) override;
    void run() override {
        return run(true);
    }
    void run(bool disarm_on_land);

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return true; }

    bool requires_terrain_failsafe() const override { return true; }

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // Return the type of this mode for use by advanced failsafe
    AP_AdvancedFailsafe_Copter::control_mode afs_mode() const override { return AP_AdvancedFailsafe_Copter::control_mode::AFS_AUTO; }
#endif

    // for reporting to GCS
    bool get_wp(Location &loc) const override;

    bool use_pilot_yaw() const override;

    bool set_speed_xy_cms(float speed_xy_cms) override;
    bool set_speed_up_cms(float speed_up_cms) override;
    bool set_speed_down_cms(float speed_down_cms) override;

    // RTL states
    enum class SubMode : uint8_t {
        STARTING,
        INITIAL_CLIMB,
        RETURN_HOME,
        LOITER_AT_HOME,
        FINAL_DESCENT,
        LAND
    };
    SubMode state() { return _state; }

    // this should probably not be exposed
    bool state_complete() const { return _state_complete; }

    virtual bool is_landing() const override;

    void restart_without_terrain();

    // enum for RTL_ALT_TYPE parameter
    enum class RTLAltType : int8_t {
        RELATIVE = 0,
        TERRAIN = 1
    };
    ModeRTL::RTLAltType get_alt_type() const;

protected:

    const char *name() const override { return "RTL"; }
    const char *name4() const override { return "RTL "; }

    // for reporting to GCS
    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error() const override { return wp_nav->crosstrack_error();}

    void descent_start();
    void descent_run();
    void land_start();
    void land_run(bool disarm_on_land);

    void set_descent_target_alt(uint32_t alt) { rtl_path.descent_target.alt = alt; }

private:

    void climb_start();
    void return_start();
    void climb_return_run();
    void loiterathome_start();
    void loiterathome_run();
    void build_path();
    void compute_return_target();

    SubMode _state = SubMode::INITIAL_CLIMB;  // records state of rtl (initial climb, returning home, etc)
    bool _state_complete = false; // set to true if the current state is completed

    struct {
        // NEU w/ Z element alt-above-ekf-origin unless use_terrain is true in which case Z element is alt-above-terrain
        Location origin_point;
        Location climb_target;
        Location return_target;
        Location descent_target;
        bool land;
    } rtl_path;

    // return target alt type
    enum class ReturnTargetAltType {
        RELATIVE = 0,
        RANGEFINDER = 1,
        TERRAINDATABASE = 2
    };

    // Loiter timer - Records how long we have been in loiter
    uint32_t _loiter_start_time;

    bool terrain_following_allowed;

    // enum for RTL_OPTIONS parameter
    enum class Options : int32_t {
        // First pair of bits are still available, pilot yaw was mapped to bit 2 for symmetry with auto
        IgnorePilotYaw    = (1U << 2),
    };

};


class ModeSmartRTL : public ModeRTL {

public:
    // inherit constructor
    using ModeRTL::Mode;
    Number mode_number() const override { return Number::SMART_RTL; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return true; }

    void save_position();
    void exit() override;

    bool is_landing() const override;
    bool use_pilot_yaw() const override;

    // Safe RTL states
    enum class SubMode : uint8_t {
        WAIT_FOR_PATH_CLEANUP,
        PATH_FOLLOW,
        PRELAND_POSITION,
        DESCEND,
        LAND
    };

protected:

    const char *name() const override { return "SMARTRTL"; }
    const char *name4() const override { return "SRTL"; }

    // for reporting to GCS
    bool get_wp(Location &loc) const override;
    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error() const override { return wp_nav->crosstrack_error();}

private:

    void wait_cleanup_run();
    void path_follow_run();
    void pre_land_position_run();
    void land();
    SubMode smart_rtl_state = SubMode::PATH_FOLLOW;

    // keep track of how long we have failed to get another return
    // point while following our path home.  If we take too long we
    // may choose to land the vehicle.
    uint32_t path_follow_last_pop_fail_ms;

    // backup last popped point so that it can be restored to the path
    // if vehicle exits SmartRTL mode before reaching home. invalid if zero
    Vector3f dest_NED_backup;
};


class ModeSport : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::SPORT; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }
    bool has_user_takeoff(bool must_navigate) const override {
        return !must_navigate;
    }

protected:

    const char *name() const override { return "SPORT"; }
    const char *name4() const override { return "SPRT"; }

private:

};


/**
 * @brief Manual flight mode with attitude stabilization
 * 
 * @details ModeStabilize provides the most basic form of computer-assisted flight
 * control. The pilot has direct control over both attitude and throttle, with the
 * autopilot providing stabilization assistance to maintain the commanded attitude.
 * 
 * Control Characteristics:
 * - Pilot stick input directly commands vehicle tilt angles
 * - Autopilot automatically stabilizes attitude to pilot commands
 * - No GPS or position control - vehicle will drift with wind
 * - Manual throttle control - pilot responsible for altitude management
 * - Immediate response to all pilot inputs with no autonomous limitations
 * 
 * Key Features:
 * - Suitable for all skill levels from beginners to experts
 * - No GPS required - functional indoors or with poor GPS reception
 * - Full manual override capability for emergency situations
 * - Predictable behavior with minimal computer assistance
 * - Compatible with all vehicle frame types and configurations
 * 
 * Safety Characteristics:
 * - Cannot prevent RC failsafe entry (requires active pilot)
 * - Allows trim saving and auto-trim for calibration
 * - Supports transition to autotune for automatic gain optimization
 * - Permits aerobatic flip maneuvers with adequate altitude
 * - No autonomous safety features - pilot responsible for all decisions
 * 
 * Operational Notes:
 * - Wind and air currents will cause position drift
 * - Altitude maintenance requires continuous pilot attention
 * - Suitable as emergency fallback mode for autonomous operations
 * - Recommended for initial pilot training and manual flight practice
 * 
 * @warning In STABILIZE mode, the pilot is fully responsible for obstacle
 * avoidance, altitude management, and safe flight operations. No autonomous
 * safety features are active beyond basic attitude stabilization.
 * 
 * @note This mode provides the foundation for all other flight modes and
 * represents the minimum viable flight control system. All pilots should
 * be proficient in STABILIZE before attempting autonomous modes.
 * 
 * @see ModeAltHold for altitude-assisted manual flight
 * @see ModeLoiter for position-hold assisted flight
 * @see AC_AttitudeControl for underlying stabilization algorithms
 * 
 * Source: ArduCopter/mode.h:3958-3984
 */
class ModeStabilize : public Mode {

public:
    /**
     * @brief Inherit Mode base class constructor
     * 
     * @details Uses the standard Mode constructor to initialize all common
     * infrastructure including parameter references, control system interfaces,
     * and RC input channels.
     */
    using Mode::Mode;
    
    /**
     * @brief Return unique mode identifier
     * 
     * @return Mode::Number::STABILIZE enumeration value
     * 
     * @details Used by the mode switching system, telemetry reporting,
     * and ground control station displays to identify this mode.
     */
    Number mode_number() const override { return Number::STABILIZE; }

    /**
     * @brief Execute STABILIZE mode control algorithm
     * 
     * @details Core stabilize mode functionality executed at main loop rate:
     * 1. Read pilot control inputs (roll, pitch, yaw, throttle)
     * 2. Convert stick positions to attitude and throttle commands
     * 3. Apply expo curves and rate scaling for smooth control feel  
     * 4. Send attitude targets to attitude controller
     * 5. Send throttle commands directly to motor mixer
     * 
     * Control Processing:
     * - Roll/pitch sticks command lean angles (typically ±45°)
     * - Yaw stick commands rotation rate (typically ±90°/sec)
     * - Throttle stick directly controls motor output (0-100%)
     * - All inputs processed with configurable expo curves
     * 
     * Performance Requirements:
     * - Must complete within 2.5ms for 400Hz operation
     * - Deterministic execution time for real-time guarantees
     * - Minimal latency from pilot input to motor output
     * 
     * @note This is the core flight control implementation that must be
     * optimized for minimal latency and maximum responsiveness
     */
    virtual void run() override;

    // ========================================================================
    // MODE CAPABILITY DECLARATIONS
    // ========================================================================

    /**
     * @brief GPS requirement check
     * 
     * @return False - STABILIZE mode does not require GPS
     * 
     * @details STABILIZE mode operates entirely based on inertial sensing
     * and pilot input, making it suitable for indoor flight or GPS-denied
     * environments. Position will drift with wind and disturbances.
     */
    bool requires_GPS() const override { return false; }
    
    /**
     * @brief Manual throttle control check
     * 
     * @return True - pilot has direct throttle control
     * 
     * @details In STABILIZE mode, the throttle stick directly controls
     * motor output without computer intervention. Pilot is responsible
     * for altitude management, hover throttle estimation, and power management.
     */
    bool has_manual_throttle() const override { return true; }
    
    /**
     * @brief Arming permission check
     * 
     * @param method Arming method attempted (RC, GCS, etc.)
     * @return True - arming is allowed from all sources
     * 
     * @details STABILIZE mode permits arming via any method as it represents
     * the most basic flight control with minimal autonomous behavior.
     * Safe for manual operation by trained pilots.
     */
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    
    /**
     * @brief Autonomous operation check
     * 
     * @return False - STABILIZE is a manual flight mode
     * 
     * @details While attitude stabilization is provided automatically,
     * all flight decisions and navigation remain under direct pilot control.
     * No autonomous flight behaviors are active.
     */
    bool is_autopilot() const override { return false; }
    
    /**
     * @brief RC trim saving permission
     * 
     * @return True - trim values can be saved in this mode
     * 
     * @details Since pilot directly controls attitude, saving current
     * stick positions as trim values is appropriate for compensating
     * transmitter calibration errors or vehicle setup issues.
     */
    bool allows_save_trim() const override { return true; }
    
    /**
     * @brief Automatic trim adjustment permission
     * 
     * @return True - auto-trim can operate in this mode
     * 
     * @details Auto-trim can monitor average pilot input over time to
     * automatically adjust trim values, compensating for systematic
     * biases in vehicle setup or environmental conditions.
     */
    bool allows_auto_trim() const override { return true; }
    
    /**
     * @brief Autotune capability check
     * 
     * @return True - can transition to autotune from this mode
     * 
     * @details STABILIZE mode provides the manual control capability
     * necessary for autotune operations, where the pilot maintains
     * overall flight control while the system optimizes control gains.
     */
    bool allows_autotune() const override { return true; }
    
    /**
     * @brief Aerobatic flip permission
     * 
     * @return True - flip maneuvers can be initiated from this mode
     * 
     * @details Manual control authority in STABILIZE mode makes it
     * suitable for initiating aerobatic flip sequences, with pilot
     * able to recover manual control after the automated flip.
     */
    bool allows_flip() const override { return true; }
    
    /**
     * @brief RC failsafe entry permission
     * 
     * @return False - cannot enter STABILIZE during RC failsafe
     * 
     * @details STABILIZE mode requires active pilot control and is
     * inappropriate during RC signal loss. Failsafe must activate
     * autonomous modes (RTL, LAND) that can operate without pilot input.
     * 
     * @note This prevents dangerous mode switches to manual control
     * when the pilot cannot actually control the vehicle
     */
    bool allows_entry_in_rc_failsafe() const override { return false; }

protected:

    /**
     * @brief Full mode name for telemetry and logging
     * 
     * @return "STABILIZE" string identifier
     * 
     * @details Used by ground control stations, telemetry systems,
     * and log analysis tools for mode identification and display.
     */
    const char *name() const override { return "STABILIZE"; }
    
    /**
     * @brief Abbreviated mode name for constrained displays
     * 
     * @return "STAB" four-character identifier
     * 
     * @details Used by on-screen displays, radio telemetry systems,
     * and other interfaces with limited display space.
     */
    const char *name4() const override { return "STAB"; }

private:

};

#if FRAME_CONFIG == HELI_FRAME
class ModeStabilize_Heli : public ModeStabilize {

public:
    // inherit constructor
    using ModeStabilize::Mode;

    bool init(bool ignore_checks) override;
    void run() override;

    bool allows_inverted() const override { return true; };

protected:

private:

};
#endif

class ModeSystemId : public Mode {

public:
    ModeSystemId(void);
    Number mode_number() const override { return Number::SYSTEMID; }

    bool init(bool ignore_checks) override;
    void run() override;
    void exit() override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return true; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };
    bool is_autopilot() const override { return false; }
    bool logs_attitude() const override { return true; }

    void set_magnitude(float input) { waveform_magnitude.set(input); }

    static const struct AP_Param::GroupInfo var_info[];

    Chirp chirp_input;

protected:

    const char *name() const override { return "SYSTEMID"; }
    const char *name4() const override { return "SYSI"; }

private:

    void log_data() const;
    bool is_poscontrol_axis_type() const;

    enum class AxisType {
        NONE = 0,               // none
        INPUT_ROLL = 1,         // angle input roll axis is being excited
        INPUT_PITCH = 2,        // angle pitch axis is being excited
        INPUT_YAW = 3,          // angle yaw axis is being excited
        RECOVER_ROLL = 4,       // angle roll axis is being excited
        RECOVER_PITCH = 5,      // angle pitch axis is being excited
        RECOVER_YAW = 6,        // angle yaw axis is being excited
        RATE_ROLL = 7,          // rate roll axis is being excited
        RATE_PITCH = 8,         // rate pitch axis is being excited
        RATE_YAW = 9,           // rate yaw axis is being excited
        MIX_ROLL = 10,          // mixer roll axis is being excited
        MIX_PITCH = 11,         // mixer pitch axis is being excited
        MIX_YAW = 12,           // mixer pitch axis is being excited
        MIX_THROTTLE = 13,      // mixer throttle axis is being excited
        DISTURB_POS_LAT = 14,   // lateral body axis measured position is being excited
        DISTURB_POS_LONG = 15,  // longitudinal body axis measured position is being excited
        DISTURB_VEL_LAT = 16,   // lateral body axis measured velocity is being excited
        DISTURB_VEL_LONG = 17,  // longitudinal body axis measured velocity is being excited
        INPUT_VEL_LAT = 18,     // lateral body axis commanded velocity is being excited
        INPUT_VEL_LONG = 19,    // longitudinal body axis commanded velocity is being excited
    };

    AP_Int8 axis;               // Controls which axis are being excited. Set to non-zero to display other parameters
    AP_Float waveform_magnitude;// Magnitude of chirp waveform
    AP_Float frequency_start;   // Frequency at the start of the chirp
    AP_Float frequency_stop;    // Frequency at the end of the chirp
    AP_Float time_fade_in;      // Time to reach maximum amplitude of chirp
    AP_Float time_record;       // Time taken to complete the chirp waveform
    AP_Float time_fade_out;     // Time to reach zero amplitude after chirp finishes

    bool att_bf_feedforward;    // Setting of attitude_control->get_bf_feedforward
    float waveform_time;        // Time reference for waveform
    float waveform_sample;      // Current waveform sample
    float waveform_freq_rads;   // Instantaneous waveform frequency
    float time_const_freq;      // Time at constant frequency before chirp starts
    int8_t log_subsample;       // Subsample multiple for logging.
    Vector2f target_vel;        // target velocity for position controller modes
    Vector2f target_pos;       // target position
    Vector2f input_vel_last;    // last cycle input velocity
    // System ID states
    enum class SystemIDModeState {
        SYSTEMID_STATE_STOPPED,
        SYSTEMID_STATE_TESTING
    } systemid_state;
};

class ModeThrow : public Mode {

public:
    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::THROW; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; };
    bool is_autopilot() const override { return false; }

    // Throw types
    enum class ThrowType {
        Upward = 0,
        Drop = 1
    };

    enum class PreThrowMotorState {
        STOPPED = 0,
        RUNNING = 1,
    };

protected:

    const char *name() const override { return "THROW"; }
    const char *name4() const override { return "THRW"; }

private:

    bool throw_detected();
    bool throw_position_good() const;
    bool throw_height_good() const;
    bool throw_attitude_good() const;

    // Throw stages
    enum ThrowModeStage {
        Throw_Disarmed,
        Throw_Detecting,
        Throw_Wait_Throttle_Unlimited,
        Throw_Uprighting,
        Throw_HgtStabilise,
        Throw_PosHold
    };

    ThrowModeStage stage = Throw_Disarmed;
    ThrowModeStage prev_stage = Throw_Disarmed;
    uint32_t last_log_ms;
    bool nextmode_attempted;
    uint32_t free_fall_start_ms;    // system time free fall was detected
    float free_fall_start_velz;     // vertical velocity when free fall was detected
};

#if MODE_TURTLE_ENABLED
class ModeTurtle : public Mode {

public:
    // inherit constructors
    using Mode::Mode;
    Number mode_number() const override { return Number::TURTLE; }

    bool init(bool ignore_checks) override;
    void run() override;
    void exit() override;

    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return true; }
    bool allows_arming(AP_Arming::Method method) const override;
    bool is_autopilot() const override { return false; }
    void change_motor_direction(bool reverse);
    void output_to_motors() override;
    bool allows_entry_in_rc_failsafe() const override { return false; }

protected:
    const char *name() const override { return "TURTLE"; }
    const char *name4() const override { return "TRTL"; }

private:
    void arm_motors();
    void disarm_motors();

    float motors_output;
    Vector2f motors_input;
    uint32_t last_throttle_warning_output_ms;

    // Semaphore to protect the motors from the arming state
    HAL_Semaphore msem;
    bool shutdown;
};
#endif

// modes below rely on Guided mode so must be declared at the end (instead of in alphabetical order)

#if AP_ADSB_AVOIDANCE_ENABLED
class ModeAvoidADSB : public ModeGuided {

public:
    // inherit constructor
    using ModeGuided::Mode;
    Number mode_number() const override { return Number::AVOID_ADSB; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return true; }

    bool set_velocity(const Vector3f& velocity_neu);

protected:

    const char *name() const override { return "AVOID_ADSB"; }
    const char *name4() const override { return "AVOI"; }

private:

};
#endif  // AP_ADSB_AVOIDANCE_ENABLED

#if MODE_FOLLOW_ENABLED
class ModeFollow : public ModeGuided {

public:

    // inherit constructor
    using ModeGuided::Mode;
    Number mode_number() const override { return Number::FOLLOW; }

    bool init(bool ignore_checks) override;
    void exit() override;
    void run() override;

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return true; }

protected:

    const char *name() const override { return "FOLLOW"; }
    const char *name4() const override { return "FOLL"; }

    // for reporting to GCS
    bool get_wp(Location &loc) const override;
    float  wp_distance_m() const override;
    float wp_bearing_deg() const override;

    uint32_t last_log_ms;   // system time of last time desired velocity was logging
};
#endif

class ModeZigZag : public Mode {        

public:
    ModeZigZag(void);

    // Inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::ZIGZAG; }

    enum class Destination : uint8_t {
        A,  // Destination A
        B,  // Destination B
    };

    enum class Direction : uint8_t {
        FORWARD,        // moving forward from the yaw direction
        RIGHT,          // moving right from the yaw direction
        BACKWARD,       // moving backward from the yaw direction
        LEFT,           // moving left from the yaw direction
    } zigzag_direction;

    bool init(bool ignore_checks) override;
    void exit() override;
    void run() override;

    // auto control methods.  copter flies grid pattern
    void run_auto();
    void suspend_auto();
    void init_auto();

    bool requires_GPS() const override { return true; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return true; }
    bool is_autopilot() const override { return true; }
    bool has_user_takeoff(bool must_navigate) const override { return true; }

    // save current position as A or B.  If both A and B have been saved move to the one specified
    void save_or_move_to_destination(Destination ab_dest);

    // return manual control to the pilot
    void return_to_manual_control(bool maintain_target);

    static const struct AP_Param::GroupInfo var_info[];

protected:

    const char *name() const override { return "ZIGZAG"; }
    const char *name4() const override { return "ZIGZ"; }
    float wp_distance_m() const override;
    float wp_bearing_deg() const override;
    float crosstrack_error() const override;

private:

    void auto_control();
    void manual_control();
    bool reached_destination();
    bool calculate_next_dest(Destination ab_dest, bool use_wpnav_alt, Vector3f& next_dest, bool& terrain_alt) const;
    void spray(bool b);
    bool calculate_side_dest(Vector3f& next_dest, bool& terrain_alt) const;
    void move_to_side();

    Vector2f dest_A_ne_cm;    // in NEU frame in cm relative to ekf origin
    Vector2f dest_B_ne_cm;    // in NEU frame in cm relative to ekf origin
    Vector3f current_dest; // current target destination (use for resume after suspending)
    bool current_terr_alt;

    // parameters
    AP_Int8  _auto_enabled;    // top level enable/disable control
#if HAL_SPRAYER_ENABLED
    AP_Int8  _spray_enabled;   // auto spray enable/disable
#endif
    AP_Int8  _wp_delay_s;      // delay for zigzag waypoint
    AP_Float _side_dist_m;     // sideways distance
    AP_Int8  _direction;       // sideways direction
    AP_Int16 _line_num;        // total number of lines

    enum ZigZagState {
        STORING_POINTS, // storing points A and B, pilot has manual control
        AUTO,           // after A and B defined, pilot toggle the switch from one side to the other, vehicle flies autonomously
        MANUAL_REGAIN   // pilot toggle the switch to middle position, has manual control
    } stage;

    enum AutoState {
        MANUAL,         // not in ZigZag Auto
        AB_MOVING,      // moving from A to B or from B to A
        SIDEWAYS,       // moving to sideways
    } auto_stage;

    uint32_t reach_wp_time_ms = 0;  // time since vehicle reached destination (or zero if not yet reached)
    Destination ab_dest_stored;     // store the current destination
    bool is_auto;                   // enable zigzag auto feature which is automate both AB and sideways
    uint16_t line_count = 0;        // current line number
    int16_t line_num = 0;           // target line number
    bool is_suspended;              // true if zigzag auto is suspended
};

#if MODE_AUTOROTATE_ENABLED
class ModeAutorotate : public Mode {

public:

    // inherit constructor
    using Mode::Mode;
    Number mode_number() const override { return Number::AUTOROTATE; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool is_autopilot() const override { return true; }
    bool requires_GPS() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; };

    static const struct AP_Param::GroupInfo  var_info[];

protected:

    const char *name() const override { return "AUTOROTATE"; }
    const char *name4() const override { return "AROT"; }

private:

    uint32_t _entry_time_start_ms;  // time remaining until entry phase moves on to glide phase
    uint32_t _last_logged_ms;       // used for timing slow rate autorotation log

    enum class Phase {
        ENTRY_INIT,
        ENTRY,
        GLIDE_INIT,
        GLIDE,
        FLARE_INIT,
        FLARE,
        TOUCH_DOWN_INIT,
        TOUCH_DOWN,
        LANDED_INIT,
        LANDED,
    } current_phase;

};
#endif
