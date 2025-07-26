#pragma once

/**
 * @file VTOL_Assist.h
 * @brief VTOL assistance system for fixed-wing aircraft during forward flight operations
 * 
 * @details This module provides intelligent assistance for VTOL (Vertical Take-Off and Landing)
 *          aircraft operating in forward flight modes when they encounter conditions that
 *          may compromise flight safety or performance. The system monitors multiple parameters
 *          including airspeed, altitude, and angular attitude to determine when quad assistance
 *          should be engaged to maintain stable flight.
 * 
 *          The VTOL assist system operates as a safety net for hybrid aircraft, automatically
 *          engaging multirotor assistance when fixed-wing flight becomes marginal or unsafe.
 *          This includes scenarios such as low airspeed stall conditions, excessive attitude
 *          errors, altitude loss events, and pilot-commanded force assistance modes.
 * 
 * @note This system is specifically designed for QuadPlane configurations and requires
 *       integration with the AP_Motors multirotor control system.
 * @warning Improper configuration of assist parameters can affect vehicle stability
 *          and should be tuned carefully for each aircraft configuration.
 * 
 * Source: /ArduPlane/VTOL_Assist.h - VTOL flight assistance and safety systems
 */

class QuadPlane;

/**
 * @brief VTOL assistance controller for hybrid aircraft operating in forward flight modes
 * 
 * @details The VTOL_Assist class provides intelligent monitoring and control assistance
 *          for VTOL aircraft when operating in fixed-wing flight modes. It continuously
 *          evaluates flight conditions and automatically engages multirotor assistance
 *          when predetermined safety thresholds are exceeded.
 * 
 *          The system implements multiple assistance triggers:
 *          - Speed-based assistance for low airspeed conditions
 *          - Angle-based assistance for excessive attitude deviations
 *          - Altitude-based assistance for rapid altitude loss
 *          - Force assistance for pilot-commanded intervention
 * 
 *          Each assistance mode includes configurable hysteresis to prevent oscillation
 *          between assistance states and ensure stable flight behavior.
 * 
 * Architecture Integration:
 * - Integrates with QuadPlane controller for multirotor assistance commands
 * - Uses AP_Param system for persistent parameter storage and ground station configuration
 * - Implements state machine logic for reliable assistance mode transitions
 * - Provides comprehensive logging interface for flight analysis and debugging
 * 
 * @note This class operates at the main control loop rate (typically 50-400Hz) and
 *       must maintain deterministic execution for real-time flight control.
 * @warning All assistance parameters must be properly calibrated for the specific
 *          aircraft configuration to ensure safe and effective operation.
 */
class VTOL_Assist {
public:
    /**
     * @brief Construct VTOL assistance controller with QuadPlane integration
     * 
     * @details Initializes the VTOL assist system with a reference to the parent
     *          QuadPlane controller. This reference enables the assist system to
     *          access vehicle state information and command multirotor assistance
     *          when required conditions are met.
     * 
     * @param[in] _quadplane Reference to QuadPlane controller for vehicle integration
     * 
     * @note The QuadPlane reference must remain valid for the lifetime of this object
     */
    VTOL_Assist(QuadPlane& _quadplane):quadplane(_quadplane) {};

    /**
     * @brief Evaluate current flight conditions and determine if VTOL assistance is required
     * 
     * @details This is the primary decision function that analyzes multiple flight parameters
     *          to determine when multirotor assistance should be engaged. The function evaluates:
     *          - Airspeed relative to configured minimum threshold
     *          - Angular attitude errors exceeding configured limits
     *          - Altitude loss rates beyond acceptable parameters
     *          - Pilot force assistance commands
     * 
     *          The decision process includes hysteresis logic to prevent oscillation
     *          between assistance states and ensure smooth transitions.
     * 
     * @param[in] aspeed Current airspeed measurement in m/s
     * @param[in] have_airspeed True if airspeed sensor is providing valid data
     * 
     * @return true if VTOL assistance should be engaged, false if fixed-wing flight is adequate
     * 
     * @note This function is called at main control loop rate (typically 50-400Hz)
     * @warning Invalid airspeed data may trigger conservative assistance activation
     */
    bool should_assist(float aspeed, bool have_airspeed);

    /**
     * @brief Reset all assistance state variables when assistance is no longer needed
     * 
     * @details Clears all internal state variables and hysteresis timers when the system
     *          determines that VTOL assistance is no longer required. This ensures clean
     *          state transitions and prevents stale assistance conditions from affecting
     *          future assistance decisions.
     * 
     *          Reset operations include:
     *          - Clearing all hysteresis timer states
     *          - Resetting assistance mode flags
     *          - Clearing accumulated error conditions
     * 
     * @note Should be called when transitioning to pure fixed-wing flight modes
     * @warning Improper reset timing may cause assistance state inconsistencies
     */
    void reset();

    /**
     * @brief Minimum airspeed threshold below which VTOL assistance is activated
     * 
     * @details Configurable airspeed parameter that defines the lower boundary for
     *          safe fixed-wing flight. When measured airspeed falls below this threshold,
     *          the system will engage multirotor assistance to prevent stall conditions
     *          and maintain controlled flight.
     * 
     *          This parameter is critical for preventing loss of control in low-speed
     *          flight regimes where fixed-wing aerodynamics become insufficient for
     *          stable flight control.
     * 
     * @note Units: meters per second (m/s)
     * @note Typical range: 8-15 m/s depending on aircraft configuration
     * @warning Setting too low may allow dangerous stall conditions
     * @warning Setting too high may cause unnecessary assistance activation
     */
    AP_Float speed;

    /**
     * @brief Maximum angular attitude error before VTOL assistance activation
     * 
     * @details Angular threshold parameter that triggers assistance when vehicle
     *          attitude deviates excessively from commanded values. This prevents
     *          loss of control during aggressive maneuvers or when encountering
     *          severe turbulence that exceeds fixed-wing control authority.
     * 
     *          The assistance helps maintain attitude control when aerodynamic
     *          control surfaces become insufficient due to low airspeed or
     *          extreme attitude deviations.
     * 
     * @note Units: degrees
     * @note Typical range: 20-45 degrees depending on aircraft agility
     * @warning Excessive values may allow unrecoverable attitudes
     * @warning Conservative values may cause frequent unnecessary assistance
     */
    AP_Int8 angle;

    /**
     * @brief Altitude loss threshold for triggering emergency assistance
     * 
     * @details Altitude-based assistance parameter that monitors rapid altitude loss
     *          conditions and engages VTOL assistance to arrest descent rates that
     *          may indicate stall, structural failure, or severe atmospheric conditions.
     * 
     *          This parameter provides a safety net for preventing uncontrolled
     *          altitude loss when fixed-wing flight becomes marginal or impossible.
     * 
     * @note Units: meters below initial altitude
     * @note Typical range: 10-50 meters depending on mission criticality
     * @warning Conservative settings may interfere with normal descent operations
     * @warning Excessive values may allow dangerous altitude loss before activation
     */
    AP_Int16 alt;

    /**
     * @brief Time delay for assistance activation hysteresis
     * 
     * @details Configurable time delay that prevents oscillation between assistance
     *          and non-assistance states. This hysteresis mechanism ensures stable
     *          assistance activation by requiring trigger conditions to persist for
     *          the specified duration before engaging multirotor assistance.
     * 
     *          The delay provides filtering of transient conditions that may
     *          momentarily exceed thresholds but do not require assistance intervention.
     * 
     * @note Units: seconds
     * @note Typical range: 0.5-3.0 seconds depending on response requirements
     * @warning Short delays may cause assistance oscillation
     * @warning Long delays may prevent timely emergency response
     */
    AP_Float delay;

    /**
     * @brief Configuration options for specialized assistance behaviors
     * 
     * @details Bitfield parameter containing various configuration flags that modify
     *          the default behavior of the VTOL assistance system. These options enable
     *          customization for specific aircraft configurations or operational requirements.
     * 
     *          Available options include:
     *          - Forward flight assistance disabling
     *          - Spin recovery assistance controls
     *          - Specialized failure mode behaviors
     * 
     * @note Each bit represents a specific option flag (see OPTION enum)
     * @note Multiple options can be combined using bitwise OR operations
     * @warning Incorrect option combinations may create unsafe flight conditions
     */
    AP_Int16 options;

    /**
     * @brief Configuration option flags for specialized VTOL assistance behaviors
     * 
     * @details Enumeration defining available configuration options that modify the
     *          default operation of the VTOL assistance system. These options provide
     *          flexibility for different aircraft configurations and operational requirements.
     * 
     * Option Definitions:
     * - FW_FORCE_DISABLED: Completely disables forward flight assistance mode
     * - SPIN_DISABLED: Disables automatic spin recovery assistance
     * 
     * @note Options are stored as bitfield values and can be combined
     * @warning Disabling critical assistance modes may compromise flight safety
     */
    enum class OPTION {
        FW_FORCE_DISABLED=(1U<<0),  ///< Disable forward flight force assistance
        SPIN_DISABLED=(1U<<1),      ///< Disable automatic spin recovery assistance
    };
    
    /**
     * @brief Check if a specific assistance option is currently enabled
     * 
     * @details Utility function to test whether a particular configuration option
     *          is active in the current options bitfield. This allows conditional
     *          behavior based on user-configured assistance preferences.
     * 
     * @param[in] option Specific OPTION enum value to test
     * 
     * @return true if the specified option is enabled, false otherwise
     * 
     * @note This is a const method safe for use in read-only contexts
     * @warning Option changes require parameter save and system restart
     */
    bool option_is_set(OPTION option) const {
        return (options.get() & int32_t(option)) != 0;
    }
    
    /**
     * @brief Overall assistance system state controlled by pilot or ground station
     * 
     * @details Enumeration defining the high-level operational state of the VTOL
     *          assistance system. This state is typically controlled by pilot input
     *          or ground control station commands to enable/disable assistance
     *          functionality as required for different flight phases.
     * 
     * State Definitions:
     * - ASSIST_DISABLED: All assistance functions completely disabled
     * - ASSIST_ENABLED: Normal operation with automatic assistance triggers
     * - FORCE_ENABLED: Assistance forced active regardless of trigger conditions
     * 
     * @note State transitions should be managed carefully during flight operations
     * @warning ASSIST_DISABLED may compromise safety in marginal flight conditions
     * @warning FORCE_ENABLED may interfere with normal fixed-wing flight performance
     */
    enum class STATE {
        ASSIST_DISABLED,  ///< All assistance functions disabled
        ASSIST_ENABLED,   ///< Normal automatic assistance operation
        FORCE_ENABLED,    ///< Force assistance active regardless of conditions
    };

    /**
     * @brief Set the overall assistance system operational state
     * 
     * @details Updates the high-level assistance state based on pilot commands or
     *          ground control station requests. This function provides external
     *          control over the assistance system's operational mode.
     * 
     *          State changes take effect immediately and override automatic
     *          assistance logic when in FORCE_ENABLED or ASSIST_DISABLED modes.
     * 
     * @param[in] _state New operational state from STATE enumeration
     * 
     * @note State changes are not persistent across power cycles
     * @warning Changing state during critical flight phases may affect safety
     */
    void set_state(STATE _state) { state = _state; }

    /**
     * @brief Query if force assistance mode is currently active
     * 
     * @details Returns the current state of pilot or ground station commanded
     *          force assistance. This mode overrides normal assistance logic
     *          and provides continuous multirotor assistance regardless of
     *          flight conditions.
     * 
     * @return true if force assistance is active, false otherwise
     * 
     * @note Primarily used for logging and telemetry reporting
     * @note Force assistance has no hysteresis and activates immediately
     */
    bool in_force_assist() const { return force_assist; }

    /**
     * @brief Query if speed-based assistance is currently active
     * 
     * @details Returns the current state of airspeed-triggered assistance.
     *          This assistance mode activates when measured airspeed falls
     *          below the configured minimum threshold for safe fixed-wing flight.
     * 
     * @return true if speed assistance is active, false otherwise
     * 
     * @note Primarily used for logging and telemetry reporting
     * @note Speed assistance has no hysteresis and responds immediately to airspeed
     */
    bool in_speed_assist() const { return speed_assist; }

    /**
     * @brief Query if altitude-based assistance is currently active
     * 
     * @details Returns the current state of altitude loss triggered assistance.
     *          This assistance mode activates when rapid altitude loss exceeds
     *          configured safety thresholds, indicating potential stall or
     *          structural issues requiring immediate intervention.
     * 
     * @return true if altitude assistance is active, false otherwise
     * 
     * @note Includes hysteresis logic to prevent oscillation
     * @note Primarily used for logging and flight analysis
     */
    bool in_alt_assist() const { return alt_error.is_active(); }

    /**
     * @brief Query if angle-based assistance is currently active
     * 
     * @details Returns the current state of attitude error triggered assistance.
     *          This assistance mode activates when vehicle attitude deviates
     *          excessively from commanded values, indicating loss of aerodynamic
     *          control authority requiring multirotor assistance.
     * 
     * @return true if angle assistance is active, false otherwise
     * 
     * @note Includes hysteresis logic to prevent oscillation
     * @note Primarily used for logging and flight analysis
     */
    bool in_angle_assist() const { return angle_error.is_active(); }

    /**
     * @brief Check if vehicle is currently in VTOL recovery mode
     * 
     * @details Evaluates current flight conditions to determine if the vehicle
     *          is operating in VTOL recovery mode, where multirotor assistance
     *          is being used to recover from potentially dangerous flight conditions
     *          that cannot be resolved through fixed-wing control alone.
     * 
     *          Recovery mode indicates active intervention to prevent loss of
     *          vehicle control and return to stable flight conditions.
     * 
     * @return true if vehicle is in VTOL recovery mode, false if operating normally
     * 
     * @note This function integrates multiple assistance state indicators
     * @note Used for flight mode logic and safety system coordination
     * @warning Recovery mode may indicate potentially dangerous flight conditions
     */
    bool check_VTOL_recovery(void);

    /**
     * @brief Generate control surface outputs for automatic spin recovery
     * 
     * @details Calculates and applies appropriate rudder and elevator control
     *          surface deflections to assist in recovery from uncontrolled spin
     *          conditions. This function implements proven spin recovery techniques
     *          to complement multirotor assistance during emergency situations.
     * 
     *          The recovery algorithm applies standard aerodynamic principles:
     *          - Opposite rudder to counter spin rotation
     *          - Forward elevator to break stall condition
     *          - Coordinated recovery sequence timing
     * 
     * @note This function directly modifies control surface outputs
     * @note Should only be called when spin conditions are detected
     * @warning Improper spin recovery inputs may worsen uncontrolled rotation
     * @warning Requires proper aircraft configuration and control surface authority
     */
    void output_spin_recovery(void);
    
private:

    /**
     * @brief Default assistance system state initialized to enabled operation
     * 
     * @details The assistance system defaults to enabled state upon initialization,
     *          providing automatic safety assistance unless explicitly disabled by
     *          pilot or ground station commands. This conservative default ensures
     *          maximum safety during system startup and initial flight operations.
     * 
     * @note This value can be overridden by pilot input or parameter settings
     * @note State is not persistent across power cycles
     */
    STATE state = STATE::ASSIST_ENABLED;

    /**
     * @brief Hysteresis controller for stable assistance mode transitions
     * 
     * @details Helper class implementing time-based hysteresis logic to prevent
     *          rapid oscillation between assistance and non-assistance states.
     *          This ensures stable flight behavior by requiring trigger conditions
     *          to persist for configurable time periods before state changes.
     * 
     *          The hysteresis mechanism prevents transient conditions from causing
     *          unnecessary assistance activation while ensuring prompt response to
     *          genuine emergency situations requiring intervention.
     * 
     * Architecture:
     * - Separate trigger and clear delay timers for asymmetric response
     * - Millisecond precision timing for accurate hysteresis control
     * - Active state tracking for external monitoring and logging
     * 
     * @note Used for angle and altitude based assistance triggers
     * @note Provides stable state transitions critical for flight safety
     * @warning Improper hysteresis timing may cause control oscillation
     */
    class Assist_Hysteresis {
    public:
        /**
         * @brief Reset hysteresis state to inactive condition
         * 
         * @details Clears all internal timing state and sets the hysteresis
         *          controller to inactive state. This ensures clean initialization
         *          and prevents stale timing data from affecting future operation.
         * 
         * @note Should be called during system initialization and mode transitions
         * @note Immediately deactivates assistance regardless of current conditions
         */
        void reset();

        /**
         * @brief Update hysteresis state based on current trigger condition
         * 
         * @details Core hysteresis logic that processes trigger conditions and
         *          timing parameters to determine when assistance should be activated
         *          or deactivated. Implements separate delay timers for trigger and
         *          clear operations to provide asymmetric response characteristics.
         * 
         *          The function tracks timing state and returns true only on the
         *          first activation to enable event-driven assistance initiation.
         * 
         * @param[in] trigger Current boolean trigger condition state
         * @param[in] now_ms Current system time in milliseconds
         * @param[in] trigger_delay_ms Time delay before activation in milliseconds
         * @param[in] clear_delay_ms Time delay before deactivation in milliseconds
         * 
         * @return true if assistance just became active, false otherwise
         * 
         * @note Return value indicates transition to active state, not current state
         * @note Must be called at consistent intervals for accurate timing
         * @warning Inconsistent timing calls may cause incorrect hysteresis behavior
         */
        bool update(const bool trigger, const uint32_t &now_ms, const uint32_t &trigger_delay_ms, const uint32_t &clear_delay_ms);

        /**
         * @brief Query current hysteresis controller active state
         * 
         * @details Returns the current active state of the hysteresis controller
         *          indicating whether assistance should be provided based on the
         *          processed trigger conditions and timing delays.
         * 
         * @return true if hysteresis controller is in active state, false otherwise
         * 
         * @note This represents the filtered state after hysteresis processing
         * @note Used by assistance logic to determine control actions
         */
        bool is_active() const { return active; }

    private:
        /**
         * @brief Timestamp of initial trigger condition detection
         * 
         * @details Records the system time when the trigger condition first
         *          becomes active, used for calculating elapsed time during
         *          the activation delay period.
         * 
         * @note Time values in milliseconds from system boot
         * @note Reset when trigger condition becomes inactive
         */
        uint32_t start_ms;

        /**
         * @brief Timestamp of most recent update call
         * 
         * @details Tracks the last time the update function was called to
         *          detect timing inconsistencies and ensure proper hysteresis
         *          operation with consistent timing intervals.
         * 
         * @note Time values in milliseconds from system boot
         * @note Used for timing validation and state consistency
         */
        uint32_t last_ms;

        /**
         * @brief Current active state of hysteresis controller
         * 
         * @details Boolean flag indicating whether the hysteresis controller
         *          is currently in active state after processing trigger
         *          conditions and timing delays.
         * 
         * @note True indicates assistance should be provided
         * @note Updated by the update() method based on timing logic
         */
        bool active;
    };

    /**
     * @brief Hysteresis controller for angle-based assistance triggers
     * 
     * @details Processes attitude error conditions with configurable timing
     *          delays to provide stable assistance activation for excessive
     *          angular deviations from commanded flight attitude.
     * 
     * @note Prevents oscillation during turbulent conditions
     * @note Uses configured angle and delay parameters
     */
    Assist_Hysteresis angle_error;

    /**
     * @brief Hysteresis controller for altitude-based assistance triggers
     * 
     * @details Processes altitude loss conditions with configurable timing
     *          delays to provide stable assistance activation for rapid
     *          altitude loss events that may indicate stall or failure.
     * 
     * @note Prevents oscillation during normal altitude changes
     * @note Uses configured altitude and delay parameters
     */
    Assist_Hysteresis alt_error;

    /**
     * @brief Force assistance activation flag without hysteresis
     * 
     * @details Boolean flag indicating pilot or ground station commanded
     *          force assistance mode. This mode activates immediately without
     *          timing delays and overrides normal assistance logic.
     * 
     * @note No hysteresis applied for immediate response
     * @note Controlled by external state commands
     */
    bool force_assist;

    /**
     * @brief Speed assistance activation flag without hysteresis
     * 
     * @details Boolean flag indicating airspeed-triggered assistance mode.
     *          Activates immediately when airspeed falls below configured
     *          threshold without timing delays for rapid stall prevention.
     * 
     * @note No hysteresis applied for immediate stall protection
     * @note Based on direct airspeed measurement comparison
     */
    bool speed_assist;

    /**
     * @brief Reference to parent QuadPlane controller for vehicle integration
     * 
     * @details Provides access to the parent QuadPlane object for retrieving
     *          vehicle state information and commanding multirotor assistance
     *          when required conditions are detected by the assist system.
     * 
     * @note Must remain valid for the lifetime of this object
     * @note Enables tight integration with vehicle control systems
     * @warning Invalid reference will cause system crashes
     */
    QuadPlane& quadplane;
};
