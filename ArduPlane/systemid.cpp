/**
 * @file systemid.cpp
 * @brief System Identification Framework for ArduPlane Quadplane Vehicle Dynamics Analysis
 * 
 * @details This module implements a comprehensive system identification framework that enables
 *          automated frequency sweep testing to analyze vehicle dynamic characteristics and
 *          response behavior for quadplane configurations. The system uses chirp waveform
 *          generation to excite various aircraft axes and records the resulting dynamic response
 *          for subsequent analysis and parameter tuning applications.
 * 
 * Source: /ArduPlane/systemid.cpp
 * 
 * @warning SAFETY CRITICAL: System identification testing should only be performed by 
 *          experienced pilots in suitable flight conditions with adequate altitude and 
 *          clearance from obstacles. The testing process introduces controlled disturbances
 *          that may affect vehicle stability and controllability.
 * 
 * @note    This functionality is only available for quadplane configurations and requires
 *          the vehicle to be armed and in a compatible flight mode that supports system ID.
 * 
 * @author  ArduPilot Development Team
 * @see     systemid.h for class interface definitions
 * @see     AP_Math/chirp.h for waveform generation algorithms
 */

#include "systemid.h"

#if AP_PLANE_SYSTEMID_ENABLED

#include <AP_Math/control.h>
#include "Plane.h"

/**
 * @brief Handle system identification via auxiliary switch control
 * 
 * @details This module provides automated system identification capabilities through
 *          configurable frequency sweep testing across multiple vehicle axes including
 *          attitude inputs, rate commands, and direct mixer outputs.
 */

/**
 * @brief System Identification Parameter Configuration Table
 * 
 * @details Defines all configurable parameters for the system identification framework,
 *          including axis selection, waveform characteristics, timing parameters, and
 *          control scaling factors. These parameters control the frequency sweep behavior
 *          and response analysis characteristics.
 * 
 * @note    Parameter modifications should be made carefully as incorrect values can lead
 *          to unstable flight behavior or inadequate system identification results.
 * 
 * @warning Magnitude and frequency parameters must be appropriate for the specific vehicle
 *          configuration and flight conditions to ensure safe operation and meaningful data.
 */
const AP_Param::GroupInfo AP_SystemID::var_info[] = {

    // @Param: _AXIS
    // @DisplayName: System identification axis
    // @Description: Controls which axis are being excited.  Set to non-zero to see more parameters
    // @User: Standard
    // @Values: 0:None, 1:Input Roll Angle, 2:Input Pitch Angle, 3:Input Yaw Angle, 4:Recovery Roll Angle, 5:Recovery Pitch Angle, 6:Recovery Yaw Angle, 7:Rate Roll, 8:Rate Pitch, 9:Rate Yaw, 10:Mixer Roll, 11:Mixer Pitch, 12:Mixer Yaw, 13:Mixer Thrust
    // @RebootRequired: False
    // @Range: 0 13
    AP_GROUPINFO_FLAGS("_AXIS", 1, AP_SystemID, axis, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: _MAGNITUDE
    // @DisplayName: System identification Chirp Magnitude
    // @Description: Magnitude of sweep in deg, deg/s and 0-1 for mixer outputs. Controls the amplitude of the excitation signal applied to the selected axis during frequency sweep testing.
    // @User: Standard
    // @Range: 0.1 45.0
    // @Units: deg, deg/s, or normalized (0-1)
    // @RebootRequired: False
    // @Warning: Excessive magnitude values may cause vehicle instability or uncontrollable flight behavior. Start with conservative values and gradually increase based on vehicle response and flight conditions.
    AP_GROUPINFO("_MAGNITUDE", 2, AP_SystemID, waveform_magnitude, 5),

    // @Param: _F_START_HZ
    // @DisplayName: System identification Start Frequency
    // @Description: Initial frequency for the logarithmic chirp waveform sweep. The system begins excitation at this frequency and progresses to the stop frequency over the recording duration. Lower frequencies capture rigid body dynamics while higher frequencies reveal structural modes and actuator bandwidth.
    // @Range: 0.01 100
    // @Units: Hz
    // @User: Standard
    // @RebootRequired: False
    // @Note: Typical aircraft dynamics are well-characterized in the 0.1-20 Hz range. Very low frequencies may not provide sufficient excitation energy.
    AP_GROUPINFO("_F_START_HZ", 3, AP_SystemID, frequency_start, 0.5f),

    // @Param: _F_STOP_HZ
    // @DisplayName: System identification Stop Frequency
    // @Description: Final frequency for the logarithmic chirp waveform sweep. Should be set to capture the highest frequency dynamics of interest, typically limited by actuator bandwidth and structural flexibility. Higher frequencies may excite unmodeled dynamics or structural modes.
    // @Range: 0.01 100
    // @Units: Hz
    // @User: Standard
    // @RebootRequired: False
    // @Warning: Frequencies above 20 Hz may excite structural vibrations or exceed actuator bandwidth, potentially causing harmful resonances or reduced control authority.
    AP_GROUPINFO("_F_STOP_HZ", 4, AP_SystemID, frequency_stop, 15),

    // @Param: _T_FADE_IN
    // @DisplayName: System identification Fade in time
    // @Description: Duration for gradual amplitude increase from zero to full magnitude at sweep initiation. Prevents abrupt excitation that could cause control upset or structural shock loading. Longer fade-in times provide smoother transitions but reduce available sweep time.
    // @Range: 0 20
    // @Units: s
    // @User: Standard
    // @RebootRequired: False
    // @Note: Fade-in should be long enough to avoid exciting high-frequency transients but short enough to preserve sweep time for data collection.
    AP_GROUPINFO("_T_FADE_IN", 5, AP_SystemID, time_fade_in, 5),

    // @Param: _T_REC
    // @DisplayName: System identification Total Sweep length
    // @Description: Total duration of the complete frequency sweep from start frequency to stop frequency. Longer sweeps provide better frequency resolution and signal-to-noise ratio but require more flight time and stable conditions. Duration affects the logarithmic frequency progression rate.
    // @Range: 0 255
    // @Units: s
    // @User: Standard
    // @RebootRequired: False
    // @Warning: Ensure adequate altitude and airspace for the complete sweep duration. Consider fuel consumption and battery capacity for extended test periods.
    AP_GROUPINFO("_T_REC", 6, AP_SystemID, time_record, 70),

    // @Param: _T_FADE_OUT
    // @DisplayName: System identification Fade out time
    // @Description: Duration for gradual amplitude decrease from full magnitude to zero at sweep completion. Provides smooth transition back to normal flight control without abrupt cessation of excitation that could cause control transients.
    // @Range: 0 5
    // @Units: s
    // @User: Standard
    // @RebootRequired: False
    // @Note: Fade-out time should be sufficient to avoid sudden control changes while minimizing total test duration.
    AP_GROUPINFO("_T_FADE_OUT", 7, AP_SystemID, time_fade_out, 1),

    // @Param: _XY_CTRL_MUL
    // @DisplayName: System identification XY control multiplier
    // @Description: Scaling factor for horizontal (XY) position and velocity control authority during system identification testing in VTOL modes. Reduces position-holding aggression to minimize interference with system ID excitation signals while maintaining basic position stability.
    // @Range: 0.05 1.0
    // @User: Standard
    // @RebootRequired: False
    // @Units: ratio
    // @Note: Lower values reduce position control interference with system ID signals but may allow larger position excursions. Balance between data quality and position hold accuracy.
    // @Warning: Very low values may result in significant position drift during testing. Monitor vehicle position closely and ensure adequate clearance from obstacles.
    AP_GROUPINFO("_XY_CTRL_MUL", 8, AP_SystemID, xy_control_mul, 0.1),
    
    AP_GROUPEND
};

/**
 * @brief AP_SystemID Constructor
 * 
 * @details Initializes the system identification framework with default parameter values
 *          and sets up the parameter object defaults for configuration management.
 *          The constructor prepares all internal state variables and parameter bindings
 *          required for frequency sweep testing operations.
 * 
 * @note    Constructor only initializes the parameter framework. Actual system ID
 *          operation requires explicit start() call after proper flight mode and
 *          safety condition verification.
 * 
 * @see     var_info for complete parameter configuration table
 * @see     start() for system identification initiation procedures
 */
AP_SystemID::AP_SystemID(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief System ID Settings Logger Message Definition
 * 
 * @details Defines the SIDS log message structure that records all system identification
 *          configuration parameters at the start of each test sequence. This provides
 *          a permanent record of test conditions for subsequent analysis and ensures
 *          traceability of system identification results.
 * 
 * @note    This message is logged once at the beginning of each system ID test sequence
 *          to capture the complete parameter configuration used for that specific test.
 */
// @LoggerMessage: SIDS
// @Description: System ID settings - Records complete system identification test configuration
// @Field: TimeUS: Time since system startup in microseconds
// @Field: Ax: The axis which is being excited (see AxisType enumeration)
// @Field: Mag: Magnitude of the chirp waveform excitation signal
// @Field: FSt: Frequency at the start of chirp sweep (Hz)
// @Field: FSp: Frequency at the end of chirp sweep (Hz)
// @Field: TFin: Time to reach maximum amplitude of chirp (fade-in duration)
// @Field: TC: Time at constant frequency before chirp starts (stabilization period)
// @Field: TR: Time taken to complete chirp waveform (total sweep duration)
// @Field: TFout: Time to reach zero amplitude after chirp finishes (fade-out duration)

/**
 * @brief Start System Identification Test Sequence
 * 
 * @details Initiates a complete system identification test with comprehensive safety
 *          checks and parameter validation. This function performs all necessary
 *          pre-flight verifications before beginning the frequency sweep excitation
 *          on the configured axis.
 * 
 * @warning SAFETY CRITICAL: This function directly affects flight control behavior.
 *          Only call when vehicle is in appropriate flight conditions with adequate
 *          altitude, airspace clearance, and experienced pilot supervision.
 * 
 * @pre     Vehicle must be armed in a quadplane configuration
 * @pre     Current flight mode must support system identification
 * @pre     Valid axis selection in configuration parameters
 * @pre     Adequate flight conditions and safety margins
 * 
 * @post    If successful, begins frequency sweep on selected axis
 * @post    Reduces XY position control authority by configured multiplier
 * @post    Logs SIDS message with complete test configuration
 * @post    Sets internal running state and initializes waveform generation
 * 
 * @note    Function includes comprehensive error checking and will abort with
 *          appropriate warning messages if safety conditions are not met.
 * 
 * @see     stop() for test termination procedures
 * @see     update() for periodic test execution
 */
void AP_SystemID::start()
{
    // Store the axis configuration to prevent changes during test execution
    start_axis = axis;

    // Comprehensive Safety and Configuration Validation
    
    // Verify axis selection is configured
    if (start_axis == AxisType::NONE) {
        gcs().send_text(MAV_SEVERITY_WARNING, "SystemID: No axis selected");
        return;
    }
    
    // Ensure quadplane capability is available (system ID requires VTOL functionality)
    if (!plane.quadplane.enabled()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "SystemID: only for quadplane");
        return;
    }
    
    // Verify current flight mode supports system identification excitation
    if (!plane.control_mode->supports_systemid()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "SystemID: Not supported in mode %s", plane.control_mode->name());
        return;
    }
    
    // Confirm vehicle is armed and ready for dynamic testing
    if (!hal.util->get_soft_armed()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "SystemID: must be armed");
        return;
    }

    // Initialize test state variables
    attitude_offset_deg.zero();   ///< Clear any previous attitude offsets
    throttle_offset = 0;          ///< Reset throttle bias to neutral

    // Store original control configuration for restoration after test
    restore.att_bf_feedforward = plane.quadplane.attitude_control->get_bf_feedforward();

    // Initialize waveform timing and frequency sweep parameters
    waveform_time = 0;
    // Calculate stabilization period: two complete cycles at starting frequency
    // This allows transients to settle before beginning the actual frequency sweep
    time_const_freq = 2.0 / frequency_start;

    // Initialize the chirp waveform generator with all timing and frequency parameters
    chirp_input.init(time_record, frequency_start, frequency_stop, time_fade_in, time_fade_out, time_const_freq);

    // Notify ground control station of successful test initiation
    gcs().send_text(MAV_SEVERITY_INFO, "SystemID Starting: axis=%d", (unsigned)axis);

#if HAL_LOGGING_ENABLED
    // Log complete test configuration for analysis and traceability
    // This SIDS message captures all parameters used for this specific test
    AP::logger().WriteStreaming("SIDS", "TimeUS,Ax,Mag,FSt,FSp,TFin,TC,TR,TFout",
                                "s--ssssss", "F--------", "QBfffffff",
                                AP_HAL::micros64(),
                                uint8_t(start_axis),
                                waveform_magnitude.get(),
                                frequency_start.get(),
                                frequency_stop.get(),
                                time_fade_in.get(),
                                time_const_freq,
                                time_record.get(),
                                time_fade_out.get());
#endif // HAL_LOGGING_ENABLED

    // Set running state to enable periodic update() execution
    running = true;
}

/**
 * @brief Stop System Identification Test and Restore Normal Control
 * 
 * @details Safely terminates the system identification test sequence and restores
 *          all flight control systems to their pre-test configuration. This function
 *          performs comprehensive cleanup to ensure smooth transition back to normal
 *          flight operations without control discontinuities.
 * 
 * @warning SAFETY CRITICAL: Proper restoration of control system state is essential
 *          for continued safe flight operation. This function must complete successfully
 *          to restore normal flight control behavior.
 * 
 * @pre     System identification test may be running (check is performed internally)
 * @post    All excitation signals cleared and set to zero
 * @post    Original control configuration fully restored
 * @post    Position control authority returned to normal levels
 * @post    Position controller re-initialized to current vehicle state
 * @post    Internal running state cleared
 * 
 * @note    Function is safe to call multiple times and includes internal state checking
 *          to prevent redundant operations or interference with non-running tests.
 * 
 * @see     start() for test initiation procedures
 * @see     update() for periodic test execution
 */
void AP_SystemID::stop()
{
    // Only perform cleanup operations if test is actually running
    if (running) {
        // Clear running state first to prevent further update() processing
        running = false;
        
        // Clear all excitation signals to return control to normal operation
        attitude_offset_deg.zero();  ///< Remove attitude command offsets
        throttle_offset = 0;         ///< Clear throttle bias injection

        // Restore original attitude control configuration
        auto *attitude_control = plane.quadplane.attitude_control;
        attitude_control->bf_feedforward(restore.att_bf_feedforward);
        
        // Clear all rate command injections for system identification
        attitude_control->rate_bf_roll_sysid_rads(0);
        attitude_control->rate_bf_pitch_sysid_rads(0);
        attitude_control->rate_bf_yaw_sysid_rads(0);
        
        // Restore full XY position control authority
        plane.quadplane.pos_control->set_NE_control_scale_factor(1);

        // Re-initialize the XY position controller with current vehicle position
        // This prevents large position errors that could cause aggressive maneuvering
        // when transitioning from reduced to full position control authority
        plane.quadplane.pos_control->init_NE_controller();

        // Notify ground control station of successful test termination
        gcs().send_text(MAV_SEVERITY_INFO, "SystemID stopped");
    }
}

/**
 * @brief Periodic System Identification Update - Main Loop Rate Execution
 * 
 * @details Core periodic update function that advances the frequency sweep waveform
 *          generation and applies the calculated excitation signal to the selected
 *          vehicle axis. This function must be called at the main flight control
 *          loop rate to ensure proper timing and smooth excitation signal generation.
 * 
 * @warning TIMING CRITICAL: This function must be called at consistent intervals
 *          matching the main control loop rate (typically 400Hz) to maintain
 *          accurate frequency sweep characteristics and avoid aliasing artifacts.
 * 
 * @pre     System identification test is running (checked internally)
 * @pre     Chirp waveform generator is properly initialized
 * @pre     Vehicle control systems are in valid state
 * 
 * @post    Waveform time advanced by actual loop time
 * @post    Current excitation sample calculated and applied to selected axis
 * @post    Instantaneous frequency updated for logging
 * @post    Position control scaling applied for VTOL modes
 * @post    High-rate sensor data logged if conditions are met
 * 
 * @note    Function automatically terminates test when sweep completion is detected
 * @note    Includes adaptive logging rate control based on configured log levels
 * 
 * @see     start() for test initiation procedures
 * @see     stop() for test termination and cleanup
 * @see     log_data() for sensor data recording
 */
void AP_SystemID::update()
{
    // Exit immediately if no test is currently running
    if (!running) {
        return;
    }
    
    // Check for natural test completion and perform cleanup
    if (chirp_input.completed()) {
        stop();
        return;
    }

    // Get actual loop execution time for accurate waveform timing
    float const last_loop_time_s = AP::scheduler().get_last_loop_time_s();

    // Advance waveform time based on actual execution timing
    waveform_time += last_loop_time_s;
    
    // Generate current excitation sample at the appropriate frequency and magnitude
    waveform_sample = chirp_input.update(waveform_time, waveform_magnitude);
    
    // Calculate instantaneous frequency for logging and analysis
    waveform_freq_rads = chirp_input.get_frequency_rads();

    // Get attitude control interface for axis-specific excitation application
    auto *attitude_control = plane.quadplane.attitude_control;

    /**
     * @brief Apply excitation signal to selected vehicle axis
     * 
     * @details Axis-specific excitation application covering multiple control loop
     *          injection points from high-level attitude commands to low-level
     *          mixer outputs. Each axis type targets different aspects of the
     *          vehicle dynamics for comprehensive system identification.
     */
    switch (start_axis) {
        case AxisType::NONE:
            // Safety check - should never reach here due to start() validation
            break;
            
        /**
         * @brief Input Attitude Axes - High-Level Command Injection
         * @details Applies excitation as attitude command offsets in degrees,
         *          allowing analysis of complete attitude control loop dynamics
         *          including outer-loop controllers and attitude tracking performance.
         */
        case AxisType::INPUT_ROLL:
            attitude_offset_deg.x = waveform_sample;  ///< Roll attitude command injection (degrees)
            break;
        case AxisType::INPUT_PITCH:
            attitude_offset_deg.y = waveform_sample;  ///< Pitch attitude command injection (degrees)
            break;
        case AxisType::INPUT_YAW:
            attitude_offset_deg.z = waveform_sample;  ///< Yaw attitude command injection (degrees)
            break;
            
        /**
         * @brief Recovery Attitude Axes - Control Loop Analysis
         * @details Similar to input axes but with feedforward disabled to isolate
         *          feedback control response characteristics and analyze controller
         *          recovery behavior without predictive compensation.
         * @warning Disabling feedforward may result in degraded tracking performance
         *          and increased control activity during excitation.
         */
        case AxisType::RECOVER_ROLL:
            attitude_offset_deg.x = waveform_sample;  ///< Roll recovery analysis
            attitude_control->bf_feedforward(false); ///< Disable feedforward for pure feedback response
            break;
        case AxisType::RECOVER_PITCH:
            attitude_offset_deg.y = waveform_sample;  ///< Pitch recovery analysis
            attitude_control->bf_feedforward(false); ///< Disable feedforward for pure feedback response
            break;
        case AxisType::RECOVER_YAW:
            attitude_offset_deg.z = waveform_sample;  ///< Yaw recovery analysis
            attitude_control->bf_feedforward(false); ///< Disable feedforward for pure feedback response
            break;
            
        /**
         * @brief Rate Command Axes - Inner Loop Excitation
         * @details Directly commands angular rate in body frame coordinates,
         *          bypassing outer attitude control loops to analyze inner-loop
         *          rate controller and actuator response characteristics.
         * @note    Rate commands in degrees/second converted to radians/second
         */
        case AxisType::RATE_ROLL:
            attitude_control->rate_bf_roll_sysid_rads(radians(waveform_sample));  ///< Direct roll rate command (rad/s)
            break;
        case AxisType::RATE_PITCH:
            attitude_control->rate_bf_pitch_sysid_rads(radians(waveform_sample)); ///< Direct pitch rate command (rad/s)
            break;
        case AxisType::RATE_YAW:
            attitude_control->rate_bf_yaw_sysid_rads(radians(waveform_sample));   ///< Direct yaw rate command (rad/s)
            break;
            
        /**
         * @brief Mixer Output Axes - Low-Level Actuator Excitation
         * @details Applies excitation directly at the motor/actuator mixing stage,
         *          bypassing all control loops to analyze pure actuator and airframe
         *          response characteristics including structural dynamics and actuator
         *          bandwidth limitations.
         * @warning Direct actuator excitation may produce large vehicle responses
         *          and should be used with conservative magnitude settings.
         */
        case AxisType::MIX_ROLL:
            attitude_control->actuator_roll_sysid(waveform_sample);    ///< Direct roll mixer injection
            break;
        case AxisType::MIX_PITCH:
            attitude_control->actuator_pitch_sysid(waveform_sample);   ///< Direct pitch mixer injection
            break;
        case AxisType::MIX_YAW:
            attitude_control->actuator_yaw_sysid(waveform_sample);     ///< Direct yaw mixer injection
            break;
        case AxisType::MIX_THROTTLE:
            throttle_offset = waveform_sample;  ///< Direct throttle/collective injection (normalized)
            break;
    }

    /**
     * @brief Reduce XY position control authority during system identification
     * 
     * @details Scales down horizontal position control aggression to minimize
     *          interference with system ID excitation signals while maintaining
     *          basic position stability. This prevents the position controller
     *          from fighting against the deliberate excitation disturbances.
     * 
     * @note    Applied continuously during testing to maintain consistent
     *          control behavior throughout the frequency sweep.
     */
    plane.quadplane.pos_control->set_NE_control_scale_factor(xy_control_mul);

    /**
     * @brief Adaptive Logging Rate Control for System Identification Data
     * 
     * @details Implements intelligent logging subsampling based on configured
     *          log levels to balance data collection quality with storage and
     *          processing constraints. Higher log levels enable more frequent
     *          data capture for detailed analysis.
     * 
     * @note    Logging frequency adapts to configured attitude logging masks:
     *          - FAST + MED: Every cycle (highest resolution)
     *          - FAST only: Every 2nd cycle (high resolution)
     *          - MED only: Every 4th cycle (medium resolution)
     *          - Neither: Every 8th cycle (low resolution)
     */
    if (log_subsample <= 0) {
        log_data();  ///< Log current system ID data sample
        
        // Determine next logging interval based on configured log masks
        if (plane.should_log(MASK_LOG_ATTITUDE_FAST) && plane.should_log(MASK_LOG_ATTITUDE_MED)) {
            log_subsample = 1;  ///< Log every cycle for maximum resolution
        } else if (plane.should_log(MASK_LOG_ATTITUDE_FAST)) {
            log_subsample = 2;  ///< Log every 2nd cycle for high resolution
        } else if (plane.should_log(MASK_LOG_ATTITUDE_MED)) {
            log_subsample = 4;  ///< Log every 4th cycle for medium resolution
        } else {
            log_subsample = 8;  ///< Log every 8th cycle for basic resolution
        }
    }
    log_subsample -= 1;  ///< Decrement subsample counter
}

/**
 * @brief System ID Data Logger Message Definition
 * 
 * @details Defines the SIDD log message structure that captures high-rate sensor
 *          measurements and excitation parameters during system identification tests.
 *          This message provides the core dataset for frequency response analysis,
 *          transfer function estimation, and dynamic characterization studies.
 * 
 * @note    Logged at adaptive rates based on configured logging levels to balance
 *          data quality with storage capacity and real-time performance constraints.
 * 
 * @see     log_data() for data collection implementation
 * @see     update() for logging rate control logic
 */
// @LoggerMessage: SIDD
// @Description: System ID high-rate sensor data for frequency response analysis
// @Field: TimeUS: Absolute timestamp since system startup (microseconds)
// @Field: Time: Relative time reference within current waveform sweep (seconds)
// @Field: Targ: Current excitation waveform sample amplitude (axis-dependent units)
// @Field: F: Instantaneous waveform frequency (Hz)
// @Field: Gx: Angular velocity X-axis (body frame roll rate, degrees/second)
// @Field: Gy: Angular velocity Y-axis (body frame pitch rate, degrees/second)
// @Field: Gz: Angular velocity Z-axis (body frame yaw rate, degrees/second)
// @Field: Ax: Linear acceleration X-axis (body frame forward, m/s²)
// @Field: Ay: Linear acceleration Y-axis (body frame right, m/s²)
// @Field: Az: Linear acceleration Z-axis (body frame down, m/s²)

/**
 * @brief Log High-Rate System Identification Sensor Data
 * 
 * @details Captures synchronized excitation and response data at high sampling rates
 *          for subsequent frequency domain analysis. Records both the applied excitation
 *          signal characteristics and the resulting vehicle dynamic response through
 *          IMU measurements of angular rates and linear accelerations.
 * 
 * @warning DATA CRITICAL: Accurate timestamping and synchronization between excitation
 *          and response measurements is essential for valid frequency response analysis.
 *          Any timing errors will corrupt transfer function estimates.
 * 
 * @pre     System identification test is running with valid waveform generation
 * @pre     IMU sensors are providing valid delta angle and velocity measurements
 * @pre     Logging system is enabled and has sufficient storage capacity
 * 
 * @post    SIDD message logged with current excitation and response data
 * @post    Attitude controller data logged for additional analysis context
 * 
 * @note    Function includes validation of sensor data quality before logging
 *          to prevent invalid measurements from corrupting the analysis dataset.
 * 
 * @see     AP_InertialSensor::get_delta_angle() for angular measurement source
 * @see     AP_InertialSensor::get_delta_velocity() for acceleration measurement source
 */
void AP_SystemID::log_data() const
{
#if HAL_LOGGING_ENABLED
    /**
     * @brief Retrieve high-rate IMU delta angle measurements
     * @details Delta angles represent integrated angular velocity over the sensor
     *          sampling interval, providing high-resolution rotational motion data
     *          essential for frequency response analysis of attitude dynamics.
     */
    Vector3f delta_angle;      ///< Integrated angular displacement (radians)
    float delta_angle_dt;      ///< Integration time interval (seconds)
    plane.ins.get_delta_angle(delta_angle, delta_angle_dt);

    /**
     * @brief Retrieve high-rate IMU delta velocity measurements  
     * @details Delta velocities represent integrated linear acceleration over the
     *          sensor sampling interval, capturing translational motion dynamics
     *          and coupling effects between control axes.
     */
    Vector3f delta_velocity;   ///< Integrated velocity change (m/s)
    float delta_velocity_dt;   ///< Integration time interval (seconds)
    plane.ins.get_delta_velocity(delta_velocity, delta_velocity_dt);

    /**
     * @brief Validate sensor measurement timing and log synchronized data
     * @details Ensures both angular and linear measurements have valid (positive)
     *          integration times before proceeding with data logging. Invalid
     *          timing would indicate sensor errors or system timing issues.
     */
    if (is_positive(delta_angle_dt) && is_positive(delta_velocity_dt)) {
        // Calculate conversion factors for delta measurements to instantaneous rates
        const float dt_ang_inv = 1.0 / delta_angle_dt;   ///< Angular rate conversion (1/seconds)
        const float dt_vel_inv = 1.0 / delta_velocity_dt; ///< Acceleration conversion (1/seconds)
        
        /**
         * @brief Log complete system identification data sample
         * @details Records synchronized excitation and response data with precise
         *          timing for frequency domain analysis. All measurements are
         *          converted to standard engineering units (degrees/second, m/s²).
         */
        AP::logger().WriteStreaming("SIDD", "TimeUS,Time,Targ,F,Gx,Gy,Gz,Ax,Ay,Az",
                                    "ss-zkkkooo", "F---------", "Qfffffffff",
                                    AP_HAL::micros64(),                              ///< Absolute system timestamp
                                    waveform_time,                                   ///< Sweep relative time
                                    waveform_sample,                                 ///< Excitation amplitude
                                    waveform_freq_rads / (2 * M_PI),               ///< Instantaneous frequency (Hz)
                                    degrees(delta_angle.x * dt_ang_inv),           ///< Roll rate (deg/s)
                                    degrees(delta_angle.y * dt_ang_inv),           ///< Pitch rate (deg/s)  
                                    degrees(delta_angle.z * dt_ang_inv),           ///< Yaw rate (deg/s)
                                    delta_velocity.x * dt_vel_inv,                  ///< Forward acceleration (m/s²)
                                    delta_velocity.y * dt_vel_inv,                  ///< Lateral acceleration (m/s²)
                                    delta_velocity.z * dt_vel_inv);                 ///< Vertical acceleration (m/s²)

        /**
         * @brief Log supplementary attitude controller data
         * @details Captures additional control system internal states at the same
         *          logging rate to provide complete context for system identification
         *          analysis including control effort and intermediate signals.
         */
        plane.quadplane.Log_Write_AttRate();
    }
#endif // HAL_LOGGING_ENABLED
}

#endif // AP_PLANE_SYSTEMID_ENABLED

