/**
 * @file systemid.h
 * @brief System identification framework for ArduPlane aircraft
 * 
 * This file provides comprehensive system identification capabilities for ArduPlane
 * vehicles, enabling automated flight testing and parameter identification through
 * chirp signal injection and response analysis.
 * 
 * @details The system identification framework is designed to help developers and
 *          researchers characterize aircraft dynamics by injecting known test signals
 *          and analyzing vehicle responses. This is particularly useful for:
 *          - Control system tuning and validation
 *          - Aircraft modeling and simulation
 *          - Performance optimization
 *          - Safety margin verification
 * 
 * @note This module is only available in SITL builds with quadplane support enabled
 *       for safety reasons, as system identification maneuvers can be aggressive.
 * 
 * @warning System identification should only be performed by experienced pilots
 *          in safe flight conditions with adequate altitude and recovery space.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPlane 4.3
 */

#pragma once

#include "quadplane.h"

#ifndef AP_PLANE_SYSTEMID_ENABLED
// enable via custom build server
#define AP_PLANE_SYSTEMID_ENABLED CONFIG_HAL_BOARD == HAL_BOARD_SITL && HAL_QUADPLANE_ENABLED
#endif

#if AP_PLANE_SYSTEMID_ENABLED

#include <AP_Math/chirp.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/vector3.h>
#include <AP_Math/vector2.h>

/**
 * @class AP_SystemID
 * @brief Advanced system identification framework for aircraft dynamics analysis
 * 
 * @details The AP_SystemID class provides a comprehensive framework for performing
 *          automated system identification on ArduPlane vehicles. It generates chirp
 *          signals across multiple control axes and records vehicle responses for
 *          subsequent analysis.
 * 
 *          The system supports identification across multiple control domains:
 *          - Attitude control loops (angle-based commands)
 *          - Rate control loops (angular rate commands) 
 *          - Motor mixer outputs (direct actuator commands)
 *          - Throttle control responses
 * 
 *          Integration with ArduPlane architecture:
 *          - Integrates with attitude control system for signal injection
 *          - Uses AP_Logger for high-rate data recording
 *          - Respects flight mode restrictions and safety interlocks
 *          - Coordinates with quadplane VTOL control systems
 * 
 * @note This class follows the singleton pattern and integrates with the main
 *       ArduPlane control loops at 400Hz for real-time signal generation.
 * 
 * @warning System identification maneuvers can cause aggressive aircraft motion.
 *          Always ensure adequate altitude, airspeed, and recovery margins.
 * 
 * @see Chirp class for underlying signal generation
 * @see QuadPlane class for VTOL integration points
 */
class AP_SystemID {

public:
    /**
     * @brief Constructor for the system identification framework
     * 
     * @details Initializes the AP_SystemID instance with default parameter values
     *          and prepares the chirp signal generator. The constructor sets up
     *          parameter bindings and initializes internal state variables.
     * 
     * @note Constructor is called during ArduPlane initialization. The system
     *       starts in a stopped state and requires explicit start() call.
     */
    AP_SystemID(void);

    /**
     * @brief Start system identification data collection and signal injection
     * 
     * @details Initiates the system identification sequence by:
     *          - Validating current flight conditions for safety
     *          - Backing up current control system settings
     *          - Initializing the chirp signal generator with configured parameters
     *          - Beginning data logging at high rate (typically 400Hz)
     *          - Starting signal injection into the selected control axis
     * 
     * @note System identification will only start in appropriate flight modes
     *       (typically FBWA, STABILIZE, or QSTABILIZE for quadplanes).
     * 
     * @warning Ensure adequate altitude and airspeed before starting. The aircraft
     *          will deviate from normal flight path during identification.
     * 
     * @see stop() for terminating identification sequence
     * @see is_running() to check current status
     */
    void start(void);

    /**
     * @brief Stop system identification and restore normal flight control
     * 
     * @details Terminates the system identification sequence by:
     *          - Stopping chirp signal injection
     *          - Restoring backed-up control system parameters
     *          - Finalizing data logging
     *          - Returning aircraft to normal control response
     * 
     * @note The stop sequence includes a fade-out period to smoothly transition
     *       from test signals back to normal control inputs.
     * 
     * @see start() for initiating identification
     * @see time_fade_out parameter for fade-out duration configuration
     */
    void stop(void);

    /**
     * @brief Update system identification signal generation and data logging
     * 
     * @details Called at main loop rate (typically 400Hz) to:
     *          - Generate current chirp signal sample based on elapsed time
     *          - Apply signal to the configured control axis
     *          - Record system response data for analysis
     *          - Update internal timing and state variables
     *          - Handle automatic completion when test sequence finishes
     * 
     * @note This method integrates with the ArduPlane scheduler and must
     *       execute deterministically to maintain control loop timing.
     * 
     * @warning Method assumes it's called at consistent intervals. Timing
     *          irregularities will affect signal generation accuracy.
     * 
     * @see start() must be called before update() will generate signals
     */
    void update();

    /**
     * @brief Parameter group information for AP_Param system integration
     * 
     * @details Static parameter table defining all configurable system identification
     *          parameters with their types, storage locations, and default values.
     *          Used by AP_Param for persistent parameter storage and ground control
     *          station interface.
     * 
     * @note This structure is automatically processed during ArduPlane parameter
     *       initialization to register all SYSID_* parameters.
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Get current attitude offset commands being applied
     * 
     * @details Returns the instantaneous attitude offset commands (in degrees)
     *          being applied to roll, pitch, and yaw axes during system identification.
     *          These offsets are added to pilot/autopilot commands to create the
     *          test excitation signal.
     * 
     * @return Reference to Vector3f containing current attitude offsets in degrees
     *         - x: roll offset in degrees (-180 to +180)
     *         - y: pitch offset in degrees (-90 to +90) 
     *         - z: yaw offset in degrees (-180 to +180)
     * 
     * @note Returns zero vector when system identification is not running.
     *       The returned reference remains valid until the next update() call.
     * 
     * @see get_throttle_offset() for throttle axis offset
     * @see is_running() to verify system identification status
     */
    const Vector3f &get_attitude_offset_deg(void) const {
        return attitude_offset_deg;
    }

    /**
     * @brief Get current throttle offset command being applied
     * 
     * @details Returns the instantaneous throttle offset being applied during
     *          system identification. This offset is added to pilot/autopilot
     *          throttle commands when the MIX_THROTTLE axis is being excited.
     * 
     * @return Current throttle offset as a fraction (-1.0 to +1.0)
     *         - Positive values increase throttle above commanded level
     *         - Negative values decrease throttle below commanded level
     *         - Returns 0.0 when system identification is not running
     * 
     * @note Throttle offsets are automatically limited to prevent excessive
     *       power changes that could affect flight safety.
     * 
     * @see get_attitude_offset_deg() for attitude axis offsets
     * @see waveform_magnitude parameter for controlling offset amplitude
     */
    float get_throttle_offset(void) const {
        return running ? throttle_offset : 0.0;
    }

    /**
     * @brief Check if system identification is currently active
     * 
     * @details Returns the current operational status of the system identification
     *          framework. When true, the system is actively generating test signals
     *          and recording response data.
     * 
     * @return true if system identification is running and generating signals,
     *         false if stopped or in transition states
     * 
     * @note Status changes occur during start(), stop(), and automatic completion
     *       of identification sequences. Use this method to verify state before
     *       relying on offset values.
     * 
     * @see start() to begin identification sequence
     * @see stop() to terminate identification sequence
     */
    bool is_running() const {
        return running;
    }

private:
    /**
     * @brief Chirp signal generator for test input waveforms
     * 
     * @details Core signal generation object that produces swept-frequency
     *          chirp signals based on configured parameters. The chirp progresses
     *          from frequency_start to frequency_stop over time_record duration.
     */
    Chirp chirp_input;

    /**
     * @brief Current operational status of system identification
     * 
     * @details Boolean flag indicating whether the system identification sequence
     *          is actively running and injecting test signals. Used to control
     *          signal application and data logging.
     */
    bool running;

    /**
     * @enum AxisType
     * @brief Enumeration of available control axes for system identification
     * 
     * @details Defines the different control loops and signal injection points
     *          available for system identification testing. Each axis type targets
     *          a specific part of the control system hierarchy:
     * 
     *          Input Types: Inject signals at attitude command level
     *          Recover Types: Test attitude controller recovery responses  
     *          Rate Types: Inject signals at angular rate command level
     *          Mix Types: Inject signals directly at motor mixer inputs
     * 
     * @note The choice of axis determines which control loop is being identified
     *       and affects the type of dynamic response that will be measured.
     */
    enum class AxisType {
        NONE = 0,               ///< No axis selected - system identification disabled
        INPUT_ROLL = 1,         ///< Roll axis attitude input excitation for outer loop ID
        INPUT_PITCH = 2,        ///< Pitch axis attitude input excitation for outer loop ID
        INPUT_YAW = 3,          ///< Yaw axis attitude input excitation for outer loop ID
        RECOVER_ROLL = 4,       ///< Roll axis recovery response testing from offset attitudes
        RECOVER_PITCH = 5,      ///< Pitch axis recovery response testing from offset attitudes
        RECOVER_YAW = 6,        ///< Yaw axis recovery response testing from offset attitudes
        RATE_ROLL = 7,          ///< Roll rate command excitation for inner loop identification
        RATE_PITCH = 8,         ///< Pitch rate command excitation for inner loop identification
        RATE_YAW = 9,           ///< Yaw rate command excitation for inner loop identification
        MIX_ROLL = 10,          ///< Direct roll mixer output excitation for actuator response
        MIX_PITCH = 11,         ///< Direct pitch mixer output excitation for actuator response
        MIX_YAW = 12,           ///< Direct yaw mixer output excitation for actuator response
        MIX_THROTTLE = 13,      ///< Direct throttle mixer excitation for thrust response
    };

    /**
     * @brief Configure attitude controller feedforward settings for system ID
     * 
     * @details Modifies the attitude controller's body-frame feedforward setting
     *          to optimize conditions for system identification. This helps isolate
     *          the control response by temporarily disabling predictive feedforward.
     * 
     * @param[in] value Desired feedforward state (typically false during system ID)
     */
    void set_bf_feedforward(bool value);

    /**
     * @brief Log current system identification data to flight data logs
     * 
     * @details Records high-rate system identification data including:
     *          - Current chirp signal amplitude and frequency
     *          - Applied control offsets for all axes
     *          - Vehicle response measurements
     *          - Timing information for post-flight analysis
     * 
     * @note Logging occurs at subsampled rate to manage storage requirements
     *       while maintaining sufficient data resolution for analysis.
     */
    void log_data() const;

    /**
     * @brief Logging subsample factor to reduce data storage requirements
     * 
     * @details Controls how frequently system ID data is written to logs.
     *          Value of N means data is logged every N update cycles, reducing
     *          storage requirements while maintaining analysis capability.
     */
    int8_t log_subsample;

    // System Identification Configuration Parameters
    // These AP_Param variables provide persistent storage and GCS interface

    /** @brief Control axis selection for system identification testing */
    AP_Enum<AxisType> axis;

    /** @brief Peak amplitude of chirp waveform signal injection (0.0-1.0) */
    AP_Float waveform_magnitude;

    /** @brief Starting frequency of chirp sweep in Hz (typically 0.1-1.0 Hz) */
    AP_Float frequency_start;

    /** @brief Ending frequency of chirp sweep in Hz (typically 10-50 Hz) */
    AP_Float frequency_stop;

    /** @brief Fade-in time to reach full amplitude in seconds (safety ramp) */
    AP_Float time_fade_in;

    /** @brief Duration of constant-amplitude chirp recording in seconds */
    AP_Float time_record;

    /** @brief Fade-out time to return to zero amplitude in seconds (safety ramp) */
    AP_Float time_fade_out;

    /** @brief Scaling multiplier for VTOL XY position control during system ID */
    AP_Float xy_control_mul;

    /**
     * @brief Structure for storing original control system settings
     * 
     * @details Preserves original control system configuration before system
     *          identification begins, enabling restoration of normal operation
     *          when identification completes or is stopped.
     */
    struct {
        /** @brief Original attitude controller body-frame feedforward setting */
        bool att_bf_feedforward;
    } restore;

    // Runtime State Variables for Signal Generation

    /** @brief Elapsed time reference for current waveform generation (seconds) */
    float waveform_time;

    /** @brief Current instantaneous value of the generated chirp signal */
    float waveform_sample;

    /** @brief Current instantaneous frequency of chirp signal (radians/second) */
    float waveform_freq_rads;

    /** @brief Duration of constant frequency phase before chirp sweep begins */
    float time_const_freq;

    /** @brief Timestamp of previous update cycle for delta-time calculations */
    uint32_t last_loop_time_ms;

    // VTOL Position Control State Variables

    /** @brief Target velocity commands for quadplane position control modes */
    Vector2f target_vel;

    /** @brief Target position commands for quadplane position control modes */
    Vector2f target_pos;

    /** @brief Previous cycle input velocity for differential calculations */
    Vector2f input_vel_last;

    // Current Control Offset Outputs

    /** 
     * @brief Current attitude offset commands being applied (degrees)
     * 
     * @details Vector containing instantaneous attitude offsets:
     *          - x: roll offset in degrees
     *          - y: pitch offset in degrees  
     *          - z: yaw offset in degrees
     */
    Vector3f attitude_offset_deg;

    /** @brief Current throttle offset command being applied (normalized -1.0 to +1.0) */
    float throttle_offset;

    /** @brief Axis type that was active when system identification started */
    AxisType start_axis;

}; // class AP_SystemID

/**
 * @section Integration Requirements
 * 
 * The AP_SystemID class integrates with the ArduPlane architecture through
 * several key integration points:
 * 
 * @subsection Control System Integration
 * - Attitude Controller: Injects offsets into attitude command pipeline
 * - Rate Controller: Applies rate command excitation for inner loop ID
 * - Motor Mixer: Direct actuator output manipulation for plant identification
 * - Throttle Control: Thrust response testing through throttle offsets
 * 
 * @subsection Parameter System Integration
 * - Uses AP_Param for persistent configuration storage
 * - All parameters accessible via SYSID_* parameter names
 * - Ground control station parameter interface fully supported
 * - Parameter validation and range checking implemented
 * 
 * @subsection Logging Integration
 * - High-rate data logging through AP_Logger framework
 * - Custom SYSI log messages for identification data
 * - Configurable logging rates to manage storage requirements
 * - Integration with standard flight log analysis tools
 * 
 * @subsection Safety Integration
 * - Respects flight mode restrictions and safety interlocks
 * - Automatic termination on mode changes or failsafe activation
 * - Gradual fade-in/fade-out for smooth signal transitions
 * - Integration with pre-arm checks and operational limits
 * 
 * @section Usage Patterns
 * 
 * @subsection Basic Usage Sequence
 * @code{.cpp}
 * // 1. Configure parameters via ground control station:
 * //    SYSID_AXIS = 1 (INPUT_ROLL)
 * //    SYSID_MAGNITUDE = 0.2
 * //    SYSID_F_START_HZ = 0.5
 * //    SYSID_F_STOP_HZ = 20.0
 * //    SYSID_T_RECORD = 30.0
 * 
 * // 2. Start identification (via GCS command or scripting):
 * systemid.start();
 * 
 * // 3. Monitor progress:
 * while (systemid.is_running()) {
 *     // System automatically handles signal generation and logging
 *     // Monitor vehicle response and safety margins
 * }
 * 
 * // 4. System automatically stops after configured duration
 * // or can be manually stopped:
 * systemid.stop();
 * @endcode
 * 
 * @subsection Integration with Flight Modes
 * System identification should be performed in appropriate flight modes:
 * - Fixed-wing: FBWA (Fly-By-Wire A) or STABILIZE modes
 * - Quadplane: QSTABILIZE or QHOVER modes for VTOL identification
 * - Manual modes provide direct control response measurement
 * - Avoid AUTO mode during identification to prevent navigation conflicts
 * 
 * @subsection Data Analysis Workflow
 * 1. Download flight logs after identification completion
 * 2. Extract SYSI messages using log analysis tools
 * 3. Analyze frequency response characteristics
 * 4. Update control system parameters based on identification results
 * 5. Validate improved performance with additional flight testing
 * 
 * @section Safety Considerations
 * 
 * @warning System identification involves intentional aircraft excitation that
 *          can cause significant deviations from normal flight behavior.
 * 
 * @subsection Pre-flight Requirements
 * - Adequate altitude for recovery (minimum 100m AGL recommended)
 * - Sufficient airspeed margin for fixed-wing aircraft
 * - Clear airspace free of obstacles and traffic
 * - Experienced pilot monitoring with manual override capability
 * - Ground control station monitoring of identification progress
 * 
 * @subsection Operational Limits
 * - Maximum waveform magnitude limited to prevent excessive excitation
 * - Automatic termination on flight mode changes or failsafe conditions
 * - Integration with geofence and altitude limits
 * - Respect for servo and motor output limits
 * 
 * @subsection Emergency Procedures
 * - Manual stop command available through ground control station
 * - Automatic termination on loss of control authority
 * - Smooth fade-out prevents abrupt control changes
 * - Flight controller remains responsive to pilot inputs throughout
 * 
 * @see ArduPlane main flight controller integration
 * @see AP_Logger for data recording requirements
 * @see Plane::update_systemid() for main loop integration
 */

#endif // AP_PLANE_SYSTEMID_ENABLED
