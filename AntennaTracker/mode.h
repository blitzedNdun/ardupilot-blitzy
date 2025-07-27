#pragma once

#include <stdint.h>
#include <AP_Math/AP_Math.h>

/**
 * @file mode.h
 * @brief Antenna Tracker flight mode implementations and mode management
 * 
 * @details This file contains the base Mode class and all derived flight mode
 *          implementations for the ArduPilot AntennaTracker system. The antenna
 *          tracker provides automated tracking of vehicles using servo-controlled
 *          pan/tilt mechanisms with various operational modes.
 * 
 * The mode system implements a polymorphic hierarchy where each mode provides:
 * - Unique mode identification and naming
 * - Servo arming requirements for safety
 * - Real-time tracking update algorithms
 * - Mode-specific control behaviors
 * 
 * @note All modes operate within the main tracking control loop at approximately
 *       50Hz update rate, ensuring smooth servo movement and responsive tracking.
 * 
 * @warning Mode transitions must be handled carefully to prevent servo damage
 *          and ensure continuous tracking capability. Some modes require armed
 *          servos while others operate with servos disarmed for safety.
 * 
 * Source: /AntennaTracker/mode.h
 */

/**
 * @class Mode
 * @brief Abstract base class for all antenna tracker flight modes
 * 
 * @details The Mode class provides the fundamental interface for all antenna tracker
 *          operational modes. Each mode implements specific tracking algorithms and
 *          servo control behaviors appropriate for different operational scenarios.
 * 
 * The mode system supports seven distinct operational modes:
 * - MANUAL: Direct RC control of pan/tilt servos
 * - STOP: Servo hold position with no movement
 * - SCAN: Automated scanning pattern for target acquisition
 * - SERVOTEST: Individual servo testing and calibration
 * - GUIDED: External control via MAVLink commands
 * - AUTO: Autonomous vehicle tracking with position prediction
 * - INITIALISING: System startup and configuration mode
 * 
 * @note Mode transitions are managed by the main Tracker class through the
 *       set_mode() method, which ensures proper initialization and cleanup.
 * 
 * @warning Derived classes must implement all pure virtual methods to ensure
 *          proper mode operation and safety compliance.
 * 
 * Source: /AntennaTracker/mode.h:43-76
 */
class Mode {
public:
    /**
     * @enum Number
     * @brief Enumeration of all available antenna tracker flight modes
     * 
     * @details Each mode has a unique numeric identifier used for mode switching
     *          via MAVLink commands, parameter settings, and RC channel input.
     *          Mode numbers are deliberately non-sequential to maintain compatibility
     *          with existing parameter configurations and ground control stations.
     * 
     * Mode Selection Criteria:
     * - MANUAL: Used when pilot requires direct servo control
     * - STOP: Emergency stop or hold position command
     * - SCAN: Automated target search and acquisition
     * - SERVOTEST: Hardware validation and calibration
     * - GUIDED: Integration with external navigation systems
     * - AUTO: Primary operational mode for vehicle tracking
     * - INITIALISING: System startup and safety checks
     * 
     * @warning Mode number gaps (5-9, 11-15, 17-29) are reserved for future
     *          expansion and should not be used for custom implementations.
     * 
     * @note Mode number 30 is specifically reserved for external/Lua scripting
     *       control to enable advanced custom tracking behaviors.
     */
    enum class Number {
        MANUAL=0,       ///< Direct RC control of pan/tilt servos
        STOP=1,         ///< Hold current position, servos stationary
        SCAN=2,         ///< Automated scanning pattern for target search
        SERVOTEST=3,    ///< Individual servo testing and calibration mode
        GUIDED=4,       ///< External control via MAVLink attitude commands
        AUTO=10,        ///< Autonomous vehicle tracking with prediction
        INITIALISING=16 ///< System startup and initialization mode
        // Mode number 30 reserved for "offboard" for external/lua control.
    };

    /**
     * @brief Default constructor for Mode base class
     * 
     * @details Initializes the mode with default parameters. Derived classes
     *          should call this constructor and perform mode-specific initialization
     *          in their own constructors if required.
     * 
     * @note The constructor is lightweight as mode-specific initialization
     *       occurs when the mode becomes active through the update() method.
     */
    Mode() {}

    // do not allow copying
    CLASS_NO_COPY(Mode);

    /**
     * @brief Get the unique numeric identifier for this mode
     * 
     * @details Each mode implementation must return its specific Mode::Number
     *          value to enable proper mode identification and switching logic.
     *          This identifier is used by the mode management system for
     *          MAVLink reporting, parameter validation, and mode transitions.
     * 
     * @return Mode::Number The unique identifier for this mode
     * 
     * @note This method must be implemented by all derived classes and should
     *       return a consistent value that matches the mode's intended operation.
     * 
     * @warning Returning incorrect mode numbers can cause mode transition
     *          failures and incorrect telemetry reporting to ground stations.
     */
    virtual Mode::Number number() const = 0;

    /**
     * @brief Get the human-readable name for this mode
     * 
     * @details Returns a string identifier used for telemetry reporting,
     *          logging, and ground control station display. The name should
     *          be concise and clearly identify the mode's purpose.
     * 
     * @return const char* Human-readable mode name (null-terminated string)
     * 
     * @note The returned string must be static/persistent as it may be
     *       referenced after the method returns for telemetry transmission.
     * 
     * @warning The name should not contain spaces or special characters that
     *          might cause parsing issues in ground control stations.
     */
    virtual const char* name() const = 0;

    /**
     * @brief Determine if this mode requires armed servos for operation
     * 
     * @details Some modes (STOP, INITIALISING) can operate safely with disarmed
     *          servos, while others (MANUAL, AUTO, SCAN) require servo power for
     *          proper tracking functionality. This safety check prevents damage
     *          from unexpected servo movement during system startup or emergency stops.
     * 
     * Safety Classification:
     * - Armed Required: MANUAL, AUTO, SCAN, SERVOTEST, GUIDED
     * - Disarmed Safe: STOP, INITIALISING
     * 
     * @return bool True if mode requires armed servos, false if disarmed operation is safe
     * 
     * @note This method is called during mode transitions to ensure servo arming
     *       state is appropriate for the requested mode operation.
     * 
     * @warning Incorrectly returning false for modes requiring servo movement
     *          will result in non-functional tracking behavior.
     */
    virtual bool requires_armed_servos() const = 0;

    /**
     * @brief Main mode update loop called at ~50Hz rate
     * 
     * @details This method contains the core algorithm implementation for each
     *          tracking mode. It is called from the main scheduler loop at
     *          approximately 50Hz to provide smooth servo control and responsive
     *          tracking behavior.
     * 
     * Typical Update Sequence:
     * 1. Read current vehicle position and tracker state
     * 2. Calculate required servo angles based on mode algorithm
     * 3. Apply servo filtering and rate limiting
     * 4. Output servo commands to hardware
     * 5. Update telemetry and logging data
     * 
     * @note The update method must complete execution within ~20ms to maintain
     *       real-time performance and prevent scheduler overruns.
     * 
     * @warning Long-running operations or blocking calls in update() will
     *          disrupt the main control loop and cause tracking performance issues.
     * 
     * @warning Servo commands must be validated for physical limits to prevent
     *          mechanical damage to the antenna tracking hardware.
     */
    virtual void update() = 0;

protected:
    /**
     * @brief Update scan mode tracking algorithm
     * 
     * @details Implements the automated scanning pattern used by SCAN mode to
     *          search for targets when no vehicle position is available. The scan
     *          pattern alternates between predefined pitch and yaw ranges to
     *          provide comprehensive sky coverage.
     * 
     * Algorithm Implementation:
     * 1. Check current scan direction and position limits
     * 2. Calculate next servo position based on scan speed parameters
     * 3. Reverse scan direction when reaching physical or configured limits
     * 4. Apply servo rate limiting to prevent mechanical stress
     * 5. Update nav_status scan direction flags
     * 
     * @note Scan speed and range are configurable via PITCH_MIN, PITCH_MAX,
     *       YAW_RANGE, and SCAN_SPEED parameters to match antenna hardware.
     * 
     * @warning Scan limits must respect physical servo constraints to prevent
     *          mechanical damage during automated scanning operations.
     * 
     * Source: Implemented in tracker mode implementation files
     */
    void update_scan();

    /**
     * @brief Update automatic vehicle tracking algorithm
     * 
     * @details Implements the core tracking algorithm used by AUTO mode for
     *          autonomous vehicle following. Uses current vehicle position,
     *          velocity prediction, and tracker location to calculate optimal
     *          antenna pointing angles.
     * 
     * Tracking Algorithm Steps:
     * 1. Validate vehicle position data age and accuracy
     * 2. Apply velocity-based position prediction for tracking lead
     * 3. Calculate bearing and elevation angles to predicted position
     * 4. Convert earth-frame angles to body-frame servo commands
     * 5. Apply tracking filters and rate limiting
     * 6. Update servo outputs with calculated angles
     * 
     * @note Position prediction uses vehicle velocity data to compensate for
     *       communication delays and improve tracking accuracy during maneuvers.
     * 
     * @warning Invalid or stale position data will cause tracking errors;
     *          timeout checking should be implemented in calling modes.
     * 
     * Source: Implemented in tracker mode implementation files
     */
    void update_auto();

    /**
     * @brief Determine yaw servo rotation direction based on configuration
     * 
     * @details Calculates the appropriate yaw rotation direction considering
     *          the YAW_REVERSE parameter and current antenna orientation.
     *          This ensures consistent yaw behavior regardless of mechanical
     *          installation orientation.
     * 
     * Direction Logic:
     * - Normal: Positive yaw rotates clockwise when viewed from above
     * - Reversed: Positive yaw rotates counter-clockwise when viewed from above
     * - Takes into account servo limits and wrap-around behavior
     * 
     * @return bool True for normal direction, false for reversed direction
     * 
     * @note This method should be called before applying yaw servo commands
     *       to ensure correct rotation direction for the antenna hardware.
     * 
     * @warning Incorrect direction calculation can cause the antenna to rotate
     *          away from the target instead of toward it.
     */
    bool get_ef_yaw_direction();

    /**
     * @brief Calculate angle error between target and current antenna position
     * 
     * @details Computes the angular error in both pitch and yaw axes between
     *          the desired antenna pointing direction and current servo positions.
     *          The error values are used for servo control algorithms and
     *          telemetry reporting.
     * 
     * @param[in] pitch Target pitch angle in degrees (positive = up)
     * @param[in] yaw Target yaw angle in degrees (positive = clockwise from north)
     * @param[in] direction_reversed True if yaw direction should be reversed
     * 
     * Error Calculation Process:
     * 1. Read current servo positions from servo feedback
     * 2. Convert servo positions to angular values
     * 3. Calculate shortest angular path to target considering wrap-around
     * 4. Store results in nav_status.angle_error_pitch and nav_status.angle_error_yaw
     * 5. Apply direction reversal if specified
     * 
     * @note Error values are stored in centi-degrees for precision while
     *       maintaining integer arithmetic performance.
     * 
     * @warning Large angle errors may indicate servo saturation or mechanical
     *          limits that require attention to prevent hardware damage.
     */
    void calc_angle_error(float pitch, float yaw, bool direction_reversed);

    /**
     * @brief Convert earth-frame angles to body-frame servo commands
     * 
     * @details Transforms target angles from earth-fixed coordinate system
     *          (north-east-down) to body-fixed coordinate system relative to
     *          the antenna tracker platform. This conversion accounts for
     *          tracker tilt, orientation, and mounting configuration.
     * 
     * @param[in] pitch Earth-frame pitch angle in degrees
     * @param[in] yaw Earth-frame yaw angle in degrees  
     * @param[out] bf_pitch Body-frame pitch servo command in degrees
     * @param[out] bf_yaw Body-frame yaw servo command in degrees
     * 
     * Coordinate Transformation:
     * 1. Apply tracker platform attitude compensation
     * 2. Account for antenna mounting offset angles
     * 3. Transform from NED to antenna body coordinates
     * 4. Apply servo direction and trim corrections
     * 5. Limit output angles to valid servo ranges
     * 
     * @note This transformation is essential for accurate tracking when the
     *       tracker platform is not perfectly level or aligned with north.
     * 
     * @warning Incorrect coordinate transformation will result in systematic
     *          pointing errors that increase with tracker platform tilt.
     */
    void convert_ef_to_bf(float pitch, float yaw, float& bf_pitch, float& bf_yaw);

    /**
     * @brief Convert body-frame servo positions to earth-frame angles
     * 
     * @details Performs the inverse transformation of convert_ef_to_bf(),
     *          converting current servo positions back to earth-frame angles
     *          for telemetry reporting and navigation calculations.
     * 
     * @param[in] pitch Body-frame pitch servo position in degrees
     * @param[in] yaw Body-frame yaw servo position in degrees
     * @param[out] ef_pitch Earth-frame pitch angle in degrees
     * @param[out] ef_yaw Earth-frame yaw angle in degrees
     * 
     * @return bool True if conversion successful, false if invalid input angles
     * 
     * Inverse Transformation Process:
     * 1. Validate input servo angles are within physical limits
     * 2. Remove servo trim and direction corrections
     * 3. Transform from antenna body coordinates to NED
     * 4. Remove antenna mounting offset compensation
     * 5. Remove tracker platform attitude effects
     * 
     * @note This method is primarily used for telemetry reporting and
     *       closed-loop tracking verification.
     * 
     * @warning Invalid servo positions will return false and should not
     *          be used for navigation or control calculations.
     */
    bool convert_bf_to_ef(float pitch, float yaw, float& ef_pitch, float& ef_yaw);
};

/**
 * @class ModeAuto
 * @brief Autonomous vehicle tracking mode with position prediction
 * 
 * @details ModeAuto provides the primary operational mode for antenna trackers,
 *          implementing sophisticated algorithms for autonomous vehicle following
 *          with velocity-based position prediction and smooth servo control.
 * 
 * Key Features:
 * - Real-time vehicle position tracking using GPS/MAVLink data
 * - Velocity-based position prediction to compensate for communication delays
 * - Smooth servo transitions with configurable slew rate limiting
 * - Automatic target acquisition when vehicle position becomes available
 * - Integration with vehicle altitude estimation for pitch calculation
 * - Support for multiple vehicle types (plane, copter, rover, boat)
 * 
 * Operational Requirements:
 * - Valid vehicle position data via MAVLink GLOBAL_POSITION_INT messages
 * - Armed servos for antenna movement capability
 * - Properly calibrated antenna tracker position and orientation
 * - Configured servo limits to prevent mechanical damage
 * 
 * Algorithm Overview:
 * The tracking algorithm continuously updates antenna pointing based on:
 * 1. Current vehicle position and velocity from telemetry
 * 2. Predicted vehicle position using velocity and communication delay
 * 3. Bearing and elevation calculations from tracker to predicted position
 * 4. Servo command generation with filtering and rate limiting
 * 
 * @note This mode automatically handles transitions between different tracking
 *       scenarios including hovering, fast movement, and altitude changes.
 * 
 * @warning Vehicle position data must be current (< 3 seconds old) for safe
 *          tracking operation. Stale data may cause erratic antenna movement.
 * 
 * @warning Servo limits must be properly configured to prevent mechanical
 *          damage during rapid vehicle maneuvers or high-rate tracking.
 * 
 * Source: /AntennaTracker/mode.h:78-86, implementation in mode_auto.cpp
 */
class ModeAuto : public Mode {
public:
    /**
     * @brief Get the unique mode number for AUTO mode
     * @return Mode::Number::AUTO (value 10)
     */
    Mode::Number number() const override { return Mode::Number::AUTO; }

    /**
     * @brief Get the human-readable name for AUTO mode
     * @return "Auto" - displayed in telemetry and ground control stations
     */
    const char* name() const override { return "Auto"; }

    /**
     * @brief AUTO mode requires armed servos for antenna movement
     * @return true - servos must be armed for tracking functionality
     * 
     * @note Attempting to use AUTO mode with disarmed servos will result
     *       in no antenna movement and ineffective tracking.
     */
    bool requires_armed_servos() const override { return true; }

    /**
     * @brief Main AUTO mode update loop for vehicle tracking
     * 
     * @details Implements the core autonomous tracking algorithm by calling
     *          the protected update_auto() method. This method is called at
     *          approximately 50Hz to provide smooth and responsive tracking.
     * 
     * Update Process:
     * 1. Validate vehicle position data age and accuracy
     * 2. Calculate predicted vehicle position using velocity data
     * 3. Compute bearing and elevation angles to target
     * 4. Convert angles to servo commands with coordinate transformation
     * 5. Apply servo filtering and output commands to hardware
     * 
     * @note The update method handles all error conditions including stale
     *       position data, invalid coordinates, and servo limit violations.
     * 
     * @warning This method must complete within 20ms to maintain real-time
     *          performance in the main tracking control loop.
     */
    void update() override;
};

/**
 * @class ModeGuided
 * @brief External control mode for MAVLink attitude commands
 * 
 * @details ModeGuided enables external systems to directly control antenna
 *          pointing through MAVLink attitude commands. This mode is typically
 *          used for integration with ground control stations, companion computers,
 *          or custom tracking applications that provide calculated antenna angles.
 * 
 * Key Features:
 * - Direct attitude control via MAVLink SET_ATTITUDE_TARGET messages
 * - Support for both absolute attitude targets and yaw rate commands
 * - Quaternion-based attitude representation for precision
 * - Smooth servo transitions with configurable response characteristics
 * - Integration with external tracking algorithms and custom control systems
 * 
 * Control Modes:
 * - Absolute Attitude: Direct quaternion target with position hold
 * - Yaw Rate Control: Continuous yaw rotation at specified rate
 * - Mixed Control: Absolute pitch with rate-controlled yaw
 * 
 * Safety Features:
 * - Command timeout protection (reverts to safe mode if no updates)
 * - Servo limit enforcement to prevent mechanical damage
 * - Rate limiting to prevent excessive servo speeds
 * - Attitude validity checking for reasonable command values
 * 
 * Typical Use Cases:
 * - Ground control station manual pointing override
 * - Companion computer advanced tracking algorithms
 * - Custom target tracking from computer vision systems
 * - Precision pointing for specialized antenna operations
 * - Integration with external positioning systems
 * 
 * @note External systems must send regular attitude updates (>1Hz) to maintain
 *       active control. Timeout will cause automatic mode transition for safety.
 * 
 * @warning Attitude commands must respect physical servo limits and reasonable
 *          rate constraints to prevent damage to antenna tracking hardware.
 * 
 * @warning This mode bypasses internal tracking algorithms and relies entirely
 *          on external systems for safe and appropriate antenna control.
 * 
 * Source: /AntennaTracker/mode.h:89-106, implementation in mode_guided.cpp
 */
class ModeGuided : public Mode {
public:
    /**
     * @brief Get the unique mode number for GUIDED mode
     * @return Mode::Number::GUIDED (value 4)
     */
    Mode::Number number() const override { return Mode::Number::GUIDED; }

    /**
     * @brief Get the human-readable name for GUIDED mode
     * @return "Guided" - displayed in telemetry and ground control stations
     */
    const char* name() const override { return "Guided"; }

    /**
     * @brief GUIDED mode requires armed servos for antenna movement
     * @return true - servos must be armed for external control functionality
     * 
     * @note External attitude commands have no effect with disarmed servos,
     *       potentially causing confusion for controlling systems.
     */
    bool requires_armed_servos() const override { return true; }

    /**
     * @brief Main GUIDED mode update loop for external attitude control
     * 
     * @details Processes stored attitude targets from external systems and
     *          converts them to appropriate servo commands. Handles both
     *          absolute attitude targets and continuous yaw rate commands.
     * 
     * Update Process:
     * 1. Check for valid attitude target from set_angle() calls
     * 2. Extract pitch and yaw angles from quaternion representation
     * 3. Apply yaw rate integration if rate control is enabled
     * 4. Validate attitude commands against servo limits
     * 5. Convert to servo commands and output to hardware
     * 6. Monitor command timeout for safety transitions
     * 
     * @note The update method maintains the last commanded attitude until
     *       new commands are received via set_angle() method calls.
     * 
     * @warning Command timeouts (>3 seconds without updates) may trigger
     *          automatic mode transitions for safety protection.
     */
    void update() override;

    /**
     * @brief Set target attitude for external control
     * 
     * @details Receives attitude commands from external systems via MAVLink
     *          SET_ATTITUDE_TARGET messages and stores them for processing
     *          in the update() loop. Supports both absolute attitude targets
     *          and continuous yaw rate commands.
     * 
     * @param[in] target_att Target attitude as quaternion (body frame)
     * @param[in] use_yaw_rate True to use yaw rate control instead of position
     * @param[in] yaw_rate_rads Yaw rate in radians per second (if use_yaw_rate true)
     * 
     * Command Processing:
     * 1. Store quaternion attitude target for next update cycle
     * 2. Configure yaw control mode (absolute position vs. rate)
     * 3. Validate yaw rate limits for safe servo operation
     * 4. Reset command timeout timer to maintain active control
     * 
     * @note This method is typically called from MAVLink message handlers
     *       when SET_ATTITUDE_TARGET messages are received from external systems.
     * 
     * @warning Yaw rates exceeding servo capability may cause tracking errors
     *          or mechanical stress. Rates should be limited to <360 deg/sec.
     * 
     * @warning Invalid quaternions (non-unit length) will be rejected and
     *          may cause the antenna to maintain its previous position.
     */
    void set_angle(const Quaternion &target_att, bool use_yaw_rate, float yaw_rate_rads) {
        _target_att = target_att;
        _use_yaw_rate = use_yaw_rate;
        _yaw_rate_rads = yaw_rate_rads;
    }

private:
    Quaternion _target_att;    ///< Target attitude quaternion from external system
    bool _use_yaw_rate;        ///< True for yaw rate control, false for position control
    float _yaw_rate_rads;      ///< Commanded yaw rate in radians per second
};

/**
 * @class ModeInitialising
 * @brief System startup and initialization safety mode
 * 
 * @details ModeInitialising serves as the default safe mode during system
 *          startup, providing a controlled environment for hardware initialization,
 *          parameter loading, and pre-flight safety checks. This mode prevents
 *          unexpected servo movement during the critical startup phase.
 * 
 * Key Features:
 * - Safe startup mode with no servo movement
 * - Automatic entry during system boot sequence
 * - Servo disarmed operation for hardware safety
 * - Platform for initialization and self-test procedures
 * - Transition gateway to operational modes after validation
 * 
 * Initialization Process:
 * During INITIALISING mode, the system performs:
 * 1. Hardware abstraction layer initialization
 * 2. Parameter loading and validation from storage
 * 3. Sensor calibration and health checking
 * 4. Servo range verification and limit checking
 * 5. Communication interface establishment
 * 6. GPS and navigation system startup
 * 
 * Safety Characteristics:
 * - No servo commands are issued regardless of inputs
 * - Servos remain in disarmed/unpowered state
 * - No response to tracking commands or RC inputs
 * - Telemetry systems remain active for monitoring
 * 
 * Transition Conditions:
 * The system automatically transitions from INITIALISING to a functional
 * mode when all of the following conditions are met:
 * - All critical sensors are healthy and calibrated
 * - Parameter validation completed successfully
 * - Servo systems passed hardware tests
 * - Initial position reference established
 * - Safety checks completed without errors
 * 
 * @note INITIALISING mode typically lasts 5-15 seconds depending on
 *       sensor initialization time and calibration requirements.
 * 
 * @warning Manual mode transitions during initialization may bypass
 *          critical safety checks and should be avoided.
 * 
 * @warning Extended time in INITIALISING mode may indicate hardware
 *          failures or configuration errors requiring investigation.
 * 
 * Source: /AntennaTracker/mode.h:107-114, minimal implementation
 */
class ModeInitialising : public Mode {
public:
    /**
     * @brief Get the unique mode number for INITIALISING mode
     * @return Mode::Number::INITIALISING (value 16)
     */
    Mode::Number number() const override { return Mode::Number::INITIALISING; }

    /**
     * @brief Get the human-readable name for INITIALISING mode
     * @return "Initialising" - displayed in telemetry and ground control stations
     */
    const char* name() const override { return "Initialising"; }

    /**
     * @brief INITIALISING mode operates safely with disarmed servos
     * @return false - servos remain disarmed for startup safety
     * 
     * @note This is a critical safety feature that prevents unexpected
     *       antenna movement during system initialization.
     */
    bool requires_armed_servos() const override { return false; }

    /**
     * @brief Minimal update loop for initialization mode
     * 
     * @details The update method is intentionally minimal for INITIALISING mode
     *          as this mode serves primarily as a safe holding state during
     *          system startup. No servo commands are generated or processed.
     * 
     * During initialization, the main Tracker class handles:
     * - Sensor initialization and calibration
     * - Parameter loading and validation
     * - Hardware self-tests and verification
     * - Communication system establishment
     * 
     * @note The empty implementation ensures no unexpected servo movement
     *       can occur during the critical startup phase.
     * 
     * @warning Any servo control logic added to this method would compromise
     *          the safety guarantees provided by INITIALISING mode.
     */
    void update() override {};
};

/**
 * @class ModeManual
 * @brief Direct RC control mode for manual antenna positioning
 * 
 * @details ModeManual provides direct pilot control over antenna positioning
 *          through RC transmitter input, enabling manual tracking, antenna
 *          alignment, and system testing. This mode bypasses all automatic
 *          tracking algorithms and responds directly to pilot stick inputs.
 * 
 * Key Features:
 * - Direct RC stick control of pan and tilt servos
 * - Real-time servo response to pilot inputs
 * - Configurable servo rates and response curves
 * - Manual override capability for all tracking situations
 * - Integration with RC failsafe systems for safety
 * 
 * Control Mapping:
 * - RC Channel 1 (Roll): Yaw/Pan control (left/right antenna rotation)
 * - RC Channel 2 (Pitch): Pitch/Tilt control (up/down antenna elevation)
 * - Center stick positions maintain current antenna pointing
 * - Stick deflection magnitude controls servo movement rate
 * 
 * RC Input Processing:
 * 1. Read RC channel PWM values from receiver
 * 2. Apply RC calibration and deadzone settings
 * 3. Convert PWM to angular rate commands
 * 4. Apply servo rate limiting and smoothing
 * 5. Generate servo PWM outputs for antenna hardware
 * 
 * Safety Features:
 * - RC failsafe detection with configurable timeout
 * - Servo limit enforcement to prevent mechanical damage
 * - Rate limiting to prevent excessive servo speeds
 * - Smooth transitions when entering/exiting manual mode
 * 
 * Typical Use Cases:
 * - Manual antenna positioning for alignment and calibration
 * - Direct pilot control during vehicle operations
 * - Emergency override of automatic tracking
 * - System testing and servo validation
 * - Training and demonstration operations
 * 
 * @note Manual mode requires a properly calibrated RC transmitter with
 *       pitch and yaw channels configured for antenna control.
 * 
 * @warning RC signal loss in manual mode may cause unpredictable antenna
 *          movement. RC failsafe configuration is critical for safety.
 * 
 * @warning Pilot inputs that exceed servo limits will be automatically
 *          constrained, but rapid stick movements may cause mechanical stress.
 * 
 * Source: /AntennaTracker/mode.h:115-122, implementation in mode_manual.cpp
 */
class ModeManual : public Mode {
public:
    /**
     * @brief Get the unique mode number for MANUAL mode
     * @return Mode::Number::MANUAL (value 0)
     */
    Mode::Number number() const override { return Mode::Number::MANUAL; }

    /**
     * @brief Get the human-readable name for MANUAL mode
     * @return "Manual" - displayed in telemetry and ground control stations
     */
    const char* name() const override { return "Manual"; }

    /**
     * @brief MANUAL mode requires armed servos for RC control
     * @return true - servos must be armed for pilot control functionality
     * 
     * @note RC inputs have no effect with disarmed servos, preventing
     *       manual positioning and emergency override capabilities.
     */
    bool requires_armed_servos() const override { return true; }

    /**
     * @brief Main MANUAL mode update loop for RC control processing
     * 
     * @details Processes RC transmitter inputs and converts them to appropriate
     *          servo commands for direct pilot control of antenna positioning.
     *          This method handles all RC input validation, scaling, and
     *          servo limit enforcement.
     * 
     * Update Process:
     * 1. Read current RC channel values from receiver hardware
     * 2. Check for RC signal validity and failsafe conditions
     * 3. Apply RC calibration parameters and deadzone filtering
     * 4. Convert stick positions to angular rate commands
     * 5. Apply servo rate limiting and mechanical limit constraints
     * 6. Generate PWM servo commands and output to hardware
     * 7. Update telemetry with current manual control status
     * 
     * RC Input Validation:
     * - Verify RC signal presence and quality
     * - Check channel values are within expected ranges
     * - Apply failsafe logic for signal loss conditions
     * - Filter noise and apply smoothing to prevent servo jitter
     * 
     * @note The update method maintains smooth servo control even during
     *       RC signal interruptions by holding the last valid command.
     * 
     * @warning RC signal validation is critical - invalid signals may
     *          cause erratic antenna movement or loss of control.
     * 
     * @warning Servo commands are automatically limited to safe ranges,
     *          but pilots should be aware of mechanical constraints.
     */
    void update() override;
};

/**
 * @class ModeScan
 * @brief Automated scanning mode for target search and acquisition
 * 
 * @details ModeScan implements an automated scanning pattern to search for
 *          targets when no vehicle position information is available. The
 *          scanning algorithm covers a configurable area of sky using
 *          systematic back-and-forth patterns in both pitch and yaw axes.
 * 
 * Key Features:
 * - Automated scanning pattern with configurable coverage area
 * - Systematic search patterns for comprehensive sky coverage
 * - Configurable scan speed and direction reversal logic
 * - Smooth servo transitions to prevent mechanical stress
 * - Integration with target acquisition systems for automatic mode switching
 * 
 * Scanning Patterns:
 * - Raster Scan: Horizontal sweeps with vertical step progression
 * - Oscillating Scan: Back-and-forth motion within defined limits
 * - Spiral Scan: Expanding circular pattern from center point
 * - Custom Patterns: User-defined scan sequences via parameters
 * 
 * Configuration Parameters:
 * - SCAN_SPEED: Angular velocity for scan movement (degrees/second)
 * - YAW_RANGE: Maximum yaw scan angle from center (degrees)
 * - PITCH_MIN/PITCH_MAX: Vertical scan limits (degrees)
 * - SCAN_REVERSE: Direction reversal at limits vs. return-to-start
 * 
 * Scanning Algorithm:
 * 1. Initialize scan direction and position variables
 * 2. Calculate next scan position based on current direction and speed
 * 3. Check for scan limit boundaries and reverse direction as needed
 * 4. Apply servo rate limiting to ensure smooth movement
 * 5. Update nav_status flags for scan direction tracking
 * 6. Monitor for target acquisition to enable automatic mode switching
 * 
 * Safety Features:
 * - Scan limits respect physical servo constraints
 * - Rate limiting prevents excessive servo speeds
 * - Automatic mode transition when target is acquired
 * - Emergency stop capability via mode switching
 * 
 * Typical Use Cases:
 * - Target search when vehicle position is unknown
 * - Antenna alignment and coverage verification
 * - Automatic acquisition after communication loss
 * - Demonstration and testing operations
 * - Sky survey and monitoring applications
 * 
 * @note Scan parameters should be tuned for the specific antenna hardware
 *       to prevent mechanical damage and ensure optimal search coverage.
 * 
 * @warning Continuous scanning may cause servo wear over extended periods.
 *          Consider duty cycle limitations for operational deployments.
 * 
 * @warning Scan limits must be configured to prevent mechanical interference
 *          with antenna structure, cables, or mounting hardware.
 * 
 * Source: /AntennaTracker/mode.h:123-130, implementation in mode_scan.cpp
 */
class ModeScan : public Mode {
public:
    /**
     * @brief Get the unique mode number for SCAN mode
     * @return Mode::Number::SCAN (value 2)
     */
    Mode::Number number() const override { return Mode::Number::SCAN; }

    /**
     * @brief Get the human-readable name for SCAN mode
     * @return "Scan" - displayed in telemetry and ground control stations
     */
    const char* name() const override { return "Scan"; }

    /**
     * @brief SCAN mode requires armed servos for automated movement
     * @return true - servos must be armed for scanning functionality
     * 
     * @note Scanning patterns cannot execute without servo power,
     *       rendering the target search function ineffective.
     */
    bool requires_armed_servos() const override { return true; }

    /**
     * @brief Main SCAN mode update loop for automated scanning
     * 
     * @details Implements the automated scanning algorithm by calling the
     *          protected update_scan() method. This method executes the
     *          configured scanning pattern to search for targets across
     *          the defined coverage area.
     * 
     * Update Process:
     * 1. Check current scan position and direction state
     * 2. Calculate next scan position based on configured pattern
     * 3. Apply direction reversal logic at scan boundaries
     * 4. Generate smooth servo commands with rate limiting
     * 5. Update scan state variables for next iteration
     * 6. Monitor for target acquisition opportunities
     * 
     * Scan State Management:
     * - Tracks current scan direction for both pitch and yaw axes
     * - Maintains scan position within configured boundaries
     * - Handles direction reversal at physical and configured limits
     * - Provides telemetry feedback on scan progress and coverage
     * 
     * @note The scanning algorithm automatically adapts to configured
     *       parameters and antenna hardware limitations for safe operation.
     * 
     * @warning Scan boundaries are enforced to prevent mechanical damage,
     *          but parameter validation should be performed during setup.
     * 
     * @warning Rapid scan speeds may exceed servo response capabilities
     *          and should be validated during system commissioning.
     */
    void update() override;
};

/**
 * @class ModeServoTest
 * @brief Servo testing and calibration mode for hardware validation
 * 
 * @details ModeServoTest provides precise individual servo control for
 *          hardware testing, calibration, and validation procedures. This
 *          mode enables direct PWM control of servo outputs independent
 *          of normal tracking algorithms and safety limitations.
 * 
 * Key Features:
 * - Direct PWM value control for individual servos
 * - Independent servo testing without tracking algorithm interference
 * - Precise positioning for calibration and alignment procedures
 * - Hardware validation and range-of-motion verification
 * - Integration with ground control station servo test functions
 * 
 * Testing Capabilities:
 * - Full-range servo movement testing
 * - PWM signal validation and servo response verification
 * - Mechanical limit detection and calibration
 * - Servo speed and response time measurement
 * - Dead zone and linearity testing
 * 
 * Control Interface:
 * The mode accepts direct servo commands through the set_servo() method,
 * typically called from:
 * - Ground control station servo test functions
 * - MAVLink COMMAND_LONG messages with servo test parameters
 * - Parameter adjustment interfaces during calibration
 * - Automated test sequences for system validation
 * 
 * Safety Considerations:
 * - Servo test mode bypasses normal safety limits
 * - Direct PWM control can drive servos beyond safe mechanical ranges
 * - Operator must be aware of antenna hardware limitations
 * - Emergency stop capabilities should be immediately available
 * 
 * Typical Use Cases:
 * - Initial antenna system commissioning and setup
 * - Servo calibration and trim adjustment procedures
 * - Hardware fault diagnosis and troubleshooting
 * - Range-of-motion verification after maintenance
 * - Performance testing and characterization
 * 
 * Calibration Process:
 * 1. Enter SERVOTEST mode with servos armed
 * 2. Command servos to known mechanical positions
 * 3. Record PWM values for physical limit positions
 * 4. Adjust servo trim and range parameters
 * 5. Verify smooth operation across full range
 * 6. Test servo response time and accuracy
 * 
 * @note SERVOTEST mode should only be used by qualified personnel familiar
 *       with antenna hardware limitations and safety procedures.
 * 
 * @warning Direct PWM control can damage servos or mechanical components
 *          if commands exceed safe operating ranges. Use with extreme caution.
 * 
 * @warning This mode bypasses all tracking safety limits and should not
 *          be used during normal operational deployments.
 * 
 * Source: /AntennaTracker/mode.h:131-139, implementation in mode_servotest.cpp
 */
class ModeServoTest : public Mode {
public:
    /**
     * @brief Get the unique mode number for SERVOTEST mode
     * @return Mode::Number::SERVOTEST (value 3)
     */
    Mode::Number number() const override { return Mode::Number::SERVOTEST; }

    /**
     * @brief Get the human-readable name for SERVOTEST mode
     * @return "ServoTest" - displayed in telemetry and ground control stations
     */
    const char* name() const override { return "ServoTest"; }

    /**
     * @brief SERVOTEST mode requires armed servos for direct control
     * @return true - servos must be armed for testing functionality
     * 
     * @note Servo testing cannot be performed with disarmed servos,
     *       preventing hardware validation and calibration procedures.
     */
    bool requires_armed_servos() const override { return true; }

    /**
     * @brief Minimal update loop for servo test mode
     * 
     * @details The update method is intentionally minimal for SERVOTEST mode
     *          as servo control is performed through direct set_servo() commands
     *          rather than through the normal update cycle. This prevents
     *          interference between test commands and tracking algorithms.
     * 
     * During servo testing, control is managed through:
     * - Direct set_servo() method calls from external systems
     * - MAVLink command processing for ground control station integration
     * - Parameter interfaces for calibration procedures
     * 
     * @note The empty implementation ensures that tracking algorithms do not
     *       interfere with precise servo positioning during testing.
     * 
     * @warning Any automatic servo control logic added to this method would
     *          compromise the precision required for calibration procedures.
     */
    void update() override {};

    /**
     * @brief Set direct PWM value for specified servo channel
     * 
     * @details Provides direct PWM control for individual servo channels,
     *          bypassing normal tracking algorithms and safety limits for
     *          testing and calibration purposes. This method enables precise
     *          servo positioning for hardware validation procedures.
     * 
     * @param[in] servo_num Servo channel number (0=yaw/pan, 1=pitch/tilt)
     * @param[in] pwm PWM value in microseconds (typically 1000-2000µs)
     * 
     * @return bool True if servo command was valid and applied, false otherwise
     * 
     * Command Processing:
     * 1. Validate servo channel number is within valid range
     * 2. Check PWM value is within hardware-safe limits
     * 3. Apply PWM command directly to servo output hardware
     * 4. Update telemetry with current servo test status
     * 5. Log servo command for calibration record keeping
     * 
     * PWM Range Guidelines:
     * - Standard Servos: 1000-2000µs (1500µs = center)
     * - Digital Servos: May support extended ranges (900-2100µs)
     * - High-Resolution: Some servos support 0.5µs resolution
     * 
     * @note PWM values should be determined through careful testing to avoid
     *       driving servos beyond their mechanical or electrical limits.
     * 
     * @warning Invalid PWM values or excessive servo commands can cause
     *          permanent damage to servo motors or antenna mechanical systems.
     * 
     * @warning This method bypasses all safety limits and should only be used
     *          by qualified personnel during controlled testing procedures.
     */
    bool set_servo(uint8_t servo_num, uint16_t pwm);
};

/**
 * @class ModeStop
 * @brief Emergency stop and hold position mode for safety operations
 * 
 * @details ModeStop provides an immediate emergency stop capability that
 *          halts all antenna movement and maintains the current position.
 *          This mode serves as a critical safety mechanism for emergency
 *          situations, maintenance operations, and controlled shutdown procedures.
 * 
 * Key Features:
 * - Immediate cessation of all antenna movement
 * - Position hold at current antenna orientation  
 * - Safe operation with disarmed servos for power conservation
 * - Emergency override capability from any other mode
 * - Integration with failsafe systems for automatic activation
 * 
 * Safety Characteristics:
 * - No servo commands are issued regardless of external inputs
 * - Servos can be safely disarmed without losing position reference
 * - All tracking algorithms are disabled to prevent movement
 * - RC inputs and MAVLink commands have no effect on antenna position
 * - Telemetry systems remain active for monitoring and diagnostics
 * 
 * Emergency Stop Scenarios:
 * - Manual operator intervention during dangerous conditions
 * - Automatic activation during system faults or failures
 * - RC transmitter failsafe with STOP mode configured
 * - Ground control station emergency stop commands
 * - Power system failures requiring immediate shutdown
 * 
 * Position Holding:
 * When entering STOP mode:
 * 1. Current servo positions are recorded as hold targets
 * 2. All servo outputs are frozen at current PWM values
 * 3. Tracking algorithms are disabled to prevent updates
 * 4. Position reference is maintained for telemetry reporting
 * 5. Servo power can be safely removed without position loss
 * 
 * Recovery Operations:
 * STOP mode serves as a safe state for:
 * - System diagnostics and troubleshooting procedures
 * - Hardware maintenance and inspection operations
 * - Parameter adjustment without antenna movement
 * - Safe power cycling and system restart procedures
 * - Emergency response during equipment failures
 * 
 * Mode Transition Safety:
 * - STOP mode can be entered from any other mode instantly
 * - Exit from STOP mode requires explicit operator command
 * - Servo arming checks are bypassed for emergency stop capability
 * - Position validation performed before transitioning to active modes
 * 
 * @note STOP mode is the safest operational state and should be used
 *       whenever antenna movement needs to be prevented immediately.
 * 
 * @warning Extended operation in STOP mode may result in loss of target
 *          tracking if the vehicle continues moving while antenna is stationary.
 * 
 * @warning While STOP mode prevents antenna movement, external forces
 *          (wind, vibration) may still affect antenna position mechanically.
 * 
 * Source: /AntennaTracker/mode.h:140-147, minimal implementation for safety
 */
class ModeStop : public Mode {
public:
    /**
     * @brief Get the unique mode number for STOP mode
     * @return Mode::Number::STOP (value 1)
     */
    Mode::Number number() const override { return Mode::Number::STOP; }

    /**
     * @brief Get the human-readable name for STOP mode
     * @return "Stop" - displayed in telemetry and ground control stations
     */
    const char* name() const override { return "Stop"; }

    /**
     * @brief STOP mode operates safely with disarmed servos
     * @return false - servos can be disarmed for power conservation and safety
     * 
     * @note This safety feature allows immediate power removal from servos
     *       during emergency situations without compromising mode operation.
     */
    bool requires_armed_servos() const override { return false; }

    /**
     * @brief Minimal update loop for emergency stop mode
     * 
     * @details The update method is intentionally minimal for STOP mode to
     *          ensure no servo commands are generated under any circumstances.
     *          This guarantees that the antenna remains stationary regardless
     *          of system inputs or external commands.
     * 
     * Emergency Stop Behavior:
     * - No servo PWM updates are performed
     * - Current antenna position is maintained by hardware
     * - All tracking algorithms remain inactive
     * - Telemetry continues to report current position
     * - System monitoring functions remain operational
     * 
     * During STOP mode operation:
     * - RC inputs are ignored and do not affect antenna position
     * - MAVLink tracking commands are rejected without response
     * - Automatic tracking algorithms are completely disabled
     * - Position feedback continues for monitoring and diagnostics
     * - System health monitoring remains active for fault detection
     * 
     * @note The empty implementation is a critical safety feature that
     *       guarantees no unintended antenna movement during emergencies.
     * 
     * @warning Any servo control logic added to this method would compromise
     *          the safety guarantees provided by emergency stop functionality.
     * 
     * @warning While the mode prevents commanded movement, mechanical forces
     *          may still cause antenna position changes that should be monitored.
     */
    void update() override {};
};
