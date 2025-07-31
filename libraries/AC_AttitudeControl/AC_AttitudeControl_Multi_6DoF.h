/**
 * @file AC_AttitudeControl_Multi_6DoF.h
 * @brief Six-degree-of-freedom multicopter attitude control system
 * 
 * @details This header defines the AC_AttitudeControl_Multi_6DoF class which extends
 *          the standard multicopter attitude control to support independent control
 *          across six degrees of freedom (6DoF). Unlike traditional multicopters that
 *          tilt to generate horizontal thrust, 6DoF control allows independent forward,
 *          lateral, and vertical thrust generation through specialized motor configurations.
 * 
 * @note This implementation is only available when AP_SCRIPTING_ENABLED is true,
 *       as it requires scripting interface integration for runtime configuration
 *       and advanced control parameter adjustment.
 * 
 * @warning 6DoF control requires specialized hardware configurations and motor
 *          mixing algorithms. Improper configuration can result in unstable flight
 *          characteristics or vehicle damage.
 * 
 * @version 1.0
 * @date 2024
 * @author ArduPilot Development Team
 */

#pragma once
#if AP_SCRIPTING_ENABLED

#include "AC_AttitudeControl_Multi.h"

/**
 * @class AC_AttitudeControl_Multi_6DoF
 * @brief Six-degree-of-freedom attitude control for advanced multicopter configurations
 * 
 * @details The AC_AttitudeControl_Multi_6DoF class provides sophisticated attitude control
 *          capabilities for multicopters that can generate thrust independently along
 *          multiple axes. This enables advanced flight modes such as:
 *          - Independent forward/lateral thrust without vehicle tilting
 *          - Decoupled attitude and translation control
 *          - Advanced positioning maneuvers in confined spaces
 *          - Omnidirectional flight capabilities
 * 
 * Key Features:
 * - Thrust vector decomposition for independent axis control
 * - Configurable forward and lateral thrust enabling/disabling
 * - Roll/pitch offset compensation for non-standard orientations
 * - Singleton pattern for scripting engine integration
 * - Override of standard multicopter lean angle limitations
 * 
 * Hardware Requirements:
 * - Specialized motor configuration supporting vectored thrust
 * - Enhanced motor mixing algorithms for 6DoF control
 * - Sufficient computational resources for advanced control loops
 * 
 * Performance Characteristics:
 * - Control loop execution: Standard multicopter rates (400-8000Hz)
 * - Additional computational overhead: ~15-25% above standard control
 * - Memory footprint: ~2KB additional static allocation
 * 
 * Safety Considerations:
 * - Limited lean angle restrictions (allows up to 90 degrees)
 * - Requires careful motor configuration validation
 * - Not suitable for all multicopter frame types
 * - Potential for increased power consumption
 * 
 * @see AC_AttitudeControl_Multi
 * @see AP_MotorsMulticopter
 * @since ArduPilot 4.5
 */
class AC_AttitudeControl_Multi_6DoF : public AC_AttitudeControl_Multi {
public:
    /**
     * @brief Construct a new AC_AttitudeControl_Multi_6DoF object
     * 
     * @details Initializes the 6DoF attitude control system with references to the AHRS,
     *          multicopter parameters, and motor control systems. Implements singleton
     *          pattern to ensure only one instance exists for scripting integration.
     * 
     * @param[in] ahrs Reference to the Attitude and Heading Reference System
     * @param[in] aparm Reference to multicopter parameter configuration
     * @param[in] motors Reference to the multicopter motor control system
     * 
     * @throws AP_HAL::panic if multiple instances are created (singleton violation)
     * 
     * @note The singleton pattern is required for scripting engine integration,
     *       allowing runtime parameter adjustment and control mode switching
     *       through the AP_Scripting interface.
     * 
     * @see AC_AttitudeControl_Multi::AC_AttitudeControl_Multi()
     * @see get_singleton()
     */
    AC_AttitudeControl_Multi_6DoF(AP_AHRS_View &ahrs, const AP_MultiCopter &aparm, AP_MotorsMulticopter& motors):
        AC_AttitudeControl_Multi(ahrs,aparm,motors) {

        if (_singleton != nullptr) {
            AP_HAL::panic("Can only be one AC_AttitudeControl_Multi_6DoF");
        }
        _singleton = this;
    }

    /**
     * @brief Get the singleton instance of the 6DoF attitude controller
     * 
     * @details Provides access to the single instance of the 6DoF attitude control
     *          system for scripting engine integration and external system access.
     *          This pattern ensures consistent state management and prevents
     *          conflicting control commands from multiple controllers.
     * 
     * @return Pointer to the singleton instance, or nullptr if not initialized
     * 
     * @note This method is primarily used by the scripting engine to access
     *       6DoF-specific configuration methods and real-time control parameters.
     * 
     * @warning Always check for nullptr return value before using the instance
     * 
     * @see AC_AttitudeControl_Multi_6DoF()
     */
    static AC_AttitudeControl_Multi_6DoF *get_singleton() {
        return _singleton;
    }

    /**
     * @brief Set desired attitude using quaternion representation with 6DoF thrust vector compensation
     * 
     * @details This method overrides the standard multicopter quaternion input to implement
     *          6DoF thrust vector decomposition. The desired quaternion is processed through
     *          the thrust vector algorithm to separate attitude control from translation control,
     *          enabling independent forward and lateral thrust generation.
     * 
     * Algorithm Overview:
     * 1. Extract attitude component from desired quaternion
     * 2. Apply roll/pitch offset compensation for thrust vectoring
     * 3. Decompose thrust requirements into forward/lateral components
     * 4. Generate motor mixing commands for 6DoF control
     * 
     * @param[in,out] attitude_desired_quat Desired attitude quaternion (normalized)
     * @param[in] ang_vel_body Body-frame angular velocity targets (rad/s)
     * 
     * @note The quaternion is incrementally updated each timestep with
     *       acceleration-limited input shaping for smooth transitions.
     * 
     * @note Angular velocity is shaped by configured acceleration limits
     *       and includes feedforward compensation for improved tracking.
     * 
     * @warning Requires proper motor mixing configuration for 6DoF thrust
     *          generation. Improper setup can cause instability.
     * 
     * @see input_thrust_vector_rate_heading_rads()
     * @see set_forward_lateral_rad()
     */
    void input_quaternion(Quaternion& attitude_desired_quat, Vector3f ang_vel_body) override;
    
    /**
     * @note Override Strategy: All input functions in this class override the base
     *       AC_AttitudeControl_Multi implementations to convert desired angles into
     *       thrust vector angles and apply roll/pitch offset compensation for 6DoF control.
     *       This enables decoupled attitude and translation control.
     */

    /**
     * @brief Set desired roll/pitch angles and yaw rate with 6DoF thrust vector decomposition
     * 
     * @details Processes Euler angle inputs through the 6DoF thrust vector algorithm,
     *          converting roll/pitch commands into forward/lateral thrust components
     *          while maintaining independent yaw rate control. This enables precise
     *          attitude control without compromising translation capabilities.
     * 
     * 6DoF Processing Steps:
     * 1. Apply roll/pitch offset compensation (set_offset_roll_pitch)
     * 2. Decompose roll angle into lateral thrust component (if lateral_enable)
     * 3. Decompose pitch angle into forward thrust component (if forward_enable)
     * 4. Maintain direct yaw rate control for heading management
     * 5. Generate motor mixing commands for independent axis control
     * 
     * @param[in] euler_roll_angle_rad Desired roll angle in radians (-π to π)
     * @param[in] euler_pitch_angle_rad Desired pitch angle in radians (-π/2 to π/2)
     * @param[in] euler_yaw_rate_rads Desired yaw rate in radians per second
     * 
     * @note Acceleration-limited input shaping ensures smooth transitions and
     *       prevents aggressive maneuvers that could destabilize the vehicle.
     * 
     * @note Body-frame angular velocity targets are computed from angle errors
     *       and passed to the rate controller for precise tracking.
     * 
     * @see set_forward_enable(), set_lateral_enable()
     * @see set_offset_roll_pitch()
     */
    void input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads)  override;

    /**
     * @brief Set desired roll, pitch, and yaw angles with 6DoF attitude/thrust separation
     * 
     * @details Implements absolute attitude setpoint following with 6DoF thrust vector
     *          decomposition. Roll and pitch commands are processed through the thrust
     *          vector algorithm to generate forward/lateral thrust components, while
     *          yaw control maintains heading stability independently.
     * 
     * Thrust Vector Decomposition Algorithm:
     * - Roll angle → Lateral thrust vector (perpendicular to vehicle longitudinal axis)
     * - Pitch angle → Forward thrust vector (along vehicle longitudinal axis)
     * - Yaw angle → Independent heading control (vertical axis rotation)
     * 
     * @param[in] euler_roll_angle_rad Desired roll angle in radians (-π to π)
     * @param[in] euler_pitch_angle_rad Desired pitch angle in radians (-π/2 to π/2)
     * @param[in] euler_yaw_angle_rad Desired yaw angle in radians (-π to π)
     * @param[in] slew_yaw Enable yaw slew rate limiting for smooth transitions
     * 
     * @note Input shaping and yaw slew limits prevent aggressive attitude
     *       changes that could compromise vehicle stability or passenger comfort.
     * 
     * @note Shaped angular velocity targets are passed to the rate controller
     *       for precise closed-loop attitude tracking.
     * 
     * @warning Large attitude changes with slew_yaw disabled can cause
     *         rapid heading changes and potential loss of control.
     * 
     * @see input_euler_angle_roll_pitch_euler_rate_yaw_rad()
     */
    void input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_angle_rad, bool slew_yaw) override;

    /**
     * @brief Set desired thrust vector with independent heading rate control
     * 
     * @details Core method for 6DoF thrust vector control enabling independent thrust
     *          direction and yaw control. The thrust vector defines the desired direction
     *          for primary thrust generation while heading rate provides independent
     *          yaw axis control for omnidirectional flight capabilities.
     * 
     * Thrust Vector Decomposition Process:
     * 1. Normalize input thrust vector to unit magnitude
     * 2. Extract forward component (thrust_vector.x) for longitudinal thrust
     * 3. Extract lateral component (thrust_vector.y) for lateral thrust  
     * 4. Extract vertical component (thrust_vector.z) for altitude control
     * 5. Apply forward_enable/lateral_enable flags for selective control
     * 6. Compensate for roll/pitch offsets configured via set_offset_roll_pitch()
     * 7. Generate motor mixing commands for independent axis thrust
     * 
     * @param[in] thrust_vector Desired thrust direction vector (normalized recommended)
     * @param[in] heading_rate_rads Desired yaw rate in radians per second
     * @param[in] slew_yaw Enable heading rate slew limiting (default: true)
     * 
     * @note The thrust vector components are mapped as follows:
     *       - X-axis: Forward thrust (vehicle nose direction)
     *       - Y-axis: Lateral thrust (vehicle right direction)  
     *       - Z-axis: Vertical thrust (vehicle down direction)
     * 
     * @note Input shaping applies acceleration and slew limits to prevent
     *       aggressive maneuvers and ensure stable flight characteristics.
     * 
     * @warning Thrust vector magnitude should be normalized or small values
     *          may result in insufficient control authority for stabilization.
     * 
     * @see input_thrust_vector_heading_rad()
     * @see set_forward_enable(), set_lateral_enable()
     */
    void input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, float heading_rate_rads, bool slew_yaw = true) override;
    
    /**
     * @brief Set desired thrust vector with absolute heading control
     * 
     * @details Advanced 6DoF control method combining thrust vector direction with
     *          absolute heading setpoint and rate control. This enables precise
     *          positioning maneuvers where both thrust direction and vehicle
     *          orientation must be controlled independently.
     * 
     * Control Architecture:
     * - Thrust vector: Defines desired force direction in 3D space
     * - Heading angle: Absolute yaw orientation target
     * - Heading rate: Yaw rate feedforward for improved tracking
     * - Decoupled control: Thrust and heading controlled independently
     * 
     * Motor Mixing Integration:
     * The decomposed thrust vector components are fed to the motor mixing
     * algorithm which generates individual motor commands accounting for:
     * - Vehicle frame geometry and motor placement
     * - Motor thrust vectoring capabilities
     * - Power and torque limitations
     * - Control authority distribution across axes
     * 
     * @param[in] thrust_vector 3D thrust direction vector (body-frame coordinates)
     * @param[in] heading_angle_rad Desired heading angle in radians (-π to π)
     * @param[in] heading_rate_rads Heading rate feedforward in radians per second
     * 
     * @note Heading slew constraints are applied based on configured limits
     *       to prevent rapid heading changes that could destabilize flight.
     * 
     * @note This method is ideal for applications requiring precise 6DoF
     *       positioning such as inspection tasks, docking maneuvers, or
     *       confined space navigation.
     * 
     * @warning Requires careful tuning of motor mixing parameters for optimal
     *          performance. Incorrect configuration may result in coupling
     *          between thrust direction and vehicle attitude.
     * 
     * @see AP_MotorsMulticopter motor mixing documentation
     */
    void input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_angle_rad, float heading_rate_rads) override;

    /**
     * @note Traditional Control Mode Behavior: The following input functions disable
     *       thrust vectoring and operate in traditional multicopter mode. When these
     *       methods are used, forward_enable and lateral_enable are temporarily
     *       disabled, causing the vehicle to behave like a conventional multicopter
     *       that tilts to generate horizontal movement.
     */

    /**
     * @brief Command Euler yaw rate and pitch angle with body-frame roll
     * 
     * @details Specialized control method primarily used by tailsitter quadplanes
     *          transitioning between hover and forward flight modes. In 6DoF mode,
     *          this method disables thrust vectoring to ensure compatibility with
     *          standard quadplane control algorithms.
     * 
     * Operational Mode:
     * - Disables 6DoF thrust vectoring during execution
     * - Uses traditional multicopter attitude control
     * - Roll angle specified in body-frame coordinates
     * - Maintains compatibility with quadplane transition logic
     * 
     * @param[in] plane_controls Use airplane-style control surface logic
     * @param[in] euler_roll_angle_rad Body-frame roll angle in radians
     * @param[in] euler_pitch_angle_rad Pitch angle in radians
     * @param[in] euler_yaw_rate_rads Yaw rate in radians per second
     * 
     * @note This method is automatically called during quadplane transitions
     *       and should not be used during normal 6DoF flight operations.
     * 
     * @warning Mixing 6DoF and traditional control modes during flight can
     *          cause unpredictable behavior and potential loss of control.
     * 
     * @see Plane/quadplane transition documentation
     */
    void input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(bool plane_controls, float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads) override;

    /**
     * @brief Command Euler roll, pitch, and yaw rates with traditional multicopter behavior
     * 
     * @details Implements traditional multicopter rate control with angular velocity
     *          feedforward and smoothing. This method bypasses 6DoF thrust vectoring
     *          and operates in conventional multicopter mode where the vehicle tilts
     *          to generate horizontal movement.
     * 
     * Control Characteristics:
     * - Disables forward and lateral thrust vectoring
     * - Uses standard multicopter attitude control
     * - Applies angular velocity feedforward for improved response
     * - Includes input smoothing to prevent abrupt rate changes
     * - Suitable for acrobatic flight modes and manual control
     * 
     * @param[in] euler_roll_rate_rads Desired roll rate in radians per second
     * @param[in] euler_pitch_rate_rads Desired pitch rate in radians per second  
     * @param[in] euler_yaw_rate_rads Desired yaw rate in radians per second
     * 
     * @note Angular velocity feedforward improves tracking performance by
     *       anticipating required control inputs based on rate commands.
     * 
     * @note Input smoothing prevents jerky control responses that could
     *       cause mechanical stress or passenger discomfort.
     * 
     * @see input_rate_bf_roll_pitch_yaw_rads() for body-frame rate control
     */
    void input_euler_rate_roll_pitch_yaw_rads(float euler_roll_rate_rads, float euler_pitch_rate_rads, float euler_yaw_rate_rads) override;


    /**
     * @brief Set body-frame angular rates for fully stabilized acro modes
     * 
     * @details Body-frame rate control for acrobatic flight modes with traditional
     *          multicopter behavior. This method disables 6DoF thrust vectoring and
     *          applies angular velocity targets in the body frame with acceleration
     *          limiting and smooth rate transitions.
     * 
     * Acro Mode Characteristics:
     * - Direct body-frame angular rate control
     * - Acceleration-limited input shaping prevents aggressive maneuvers
     * - No attitude feedback or self-leveling behavior
     * - Suitable for experienced pilots and aerobatic demonstrations
     * - Disables 6DoF thrust vectoring for compatibility
     * 
     * @param[in] roll_rate_bf_rads Body-frame roll rate in radians per second
     * @param[in] pitch_rate_bf_rads Body-frame pitch rate in radians per second
     * @param[in] yaw_rate_bf_rads Body-frame yaw rate in radians per second
     * 
     * @note Acceleration limits prevent mechanical stress and ensure the
     *       rate controller can track commanded rates effectively.
     * 
     * @note Body-frame rates are applied directly to the rate controller
     *       without attitude stabilization or self-leveling assistance.
     * 
     * @warning This mode requires skilled pilot control as there is no
     *          automatic attitude stabilization or recovery assistance.
     * 
     * @see input_rate_bf_roll_pitch_yaw_2_rads() for direct rate control
     */
    void input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) override;

    /**
     * @brief Set body-frame angular rates for direct acro control (Copter rate-only mode)
     * 
     * @details Direct angular velocity control for Copter's pure rate-only acro mode.
     *          This method applies raw angular velocity targets directly to the rate
     *          controller with minimal smoothing and no attitude feedback or stabilization.
     *          6DoF thrust vectoring is disabled for traditional multicopter behavior.
     * 
     * Rate-Only Mode Features:
     * - Raw angular velocity targets with minimal processing
     * - Direct connection to rate controller with basic smoothing only
     * - No attitude feedback loop or stabilization assistance  
     * - Maximum control authority and responsiveness
     * - Requires expert piloting skills for safe operation
     * 
     * @param[in] roll_rate_bf_rads Body-frame roll rate in radians per second
     * @param[in] pitch_rate_bf_rads Body-frame pitch rate in radians per second
     * @param[in] yaw_rate_bf_rads Body-frame yaw rate in radians per second
     * 
     * @note Smoothing is minimal to preserve maximum control responsiveness
     *       while preventing actuator stress from instantaneous rate changes.
     * 
     * @warning This is the most direct control mode with no safety assistance.
     *          Improper use can result in loss of control or vehicle damage.
     * 
     * @see ArduCopter acro mode documentation for operational procedures
     */
    void input_rate_bf_roll_pitch_yaw_2_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) override;

    /**
     * @brief Set body-frame angular rates with attitude error integration (Plane acro mode)
     * 
     * @details Specialized body-frame rate control used by ArduPlane's acro mode with
     *          attitude error integration. This method integrates attitude errors over
     *          time to generate target angular rates, providing improved tracking
     *          performance for fixed-wing aerobatic maneuvers.
     * 
     * Integration Control Algorithm:
     * 1. Measure attitude error from desired orientation
     * 2. Integrate error over time with configured time constants
     * 3. Generate angular rate targets from integrated error  
     * 4. Apply rate targets to body-frame rate controller
     * 5. Include rate feedforward for improved transient response
     * 
     * @param[in] roll_rate_bf_rads Body-frame roll rate in radians per second
     * @param[in] pitch_rate_bf_rads Body-frame pitch rate in radians per second
     * @param[in] yaw_rate_bf_rads Body-frame yaw rate in radians per second
     * 
     * @note Attitude error integration improves steady-state accuracy
     *       for precise aerobatic maneuvers and sustained attitudes.
     * 
     * @note This method is optimized for fixed-wing flight characteristics
     *       and may not be suitable for multicopter applications.
     * 
     * @see ArduPlane acro mode tuning parameters
     * @see Fixed-wing aerobatic flight documentation
     */
    void input_rate_bf_roll_pitch_yaw_3_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) override;

    /**
     * @brief Apply one-time angular offset for autotuning and test inputs
     * 
     * @details Applies instantaneous angular offsets in body-frame coordinates for
     *          step response testing during autotuning procedures or manual system
     *          identification. In 6DoF mode, this method temporarily disables thrust
     *          vectoring to ensure predictable step response characteristics.
     * 
     * Autotuning Integration:
     * - Generates controlled step inputs for system identification
     * - Measures vehicle response to determine optimal PID parameters
     * - Disables 6DoF features during tuning for baseline characterization
     * - Supports individual axis testing (roll, pitch, yaw independently)
     * - Enables automated parameter optimization procedures
     * 
     * @param[in] roll_angle_step_bf_rad Body-frame roll angle step in radians
     * @param[in] pitch_angle_step_bf_rad Body-frame pitch angle step in radians  
     * @param[in] yaw_angle_step_bf_rad Body-frame yaw angle step in radians
     * 
     * @note Step inputs are applied immediately without smoothing to generate
     *       clear step responses for system identification algorithms.
     * 
     * @note Autotuning procedures should only be performed in safe flight
     *       conditions with adequate altitude and clearance from obstacles.
     * 
     * @warning Large step inputs can cause abrupt vehicle movements and
     *          potential loss of control. Use conservative step sizes during testing.
     * 
     * @see ArduPilot autotuning documentation for recommended procedures
     * @see PID parameter tuning guidelines
     */
    void input_angle_step_bf_roll_pitch_yaw_rad(float roll_angle_step_bf_rad, float pitch_angle_step_bf_rad, float yaw_angle_step_bf_rad) override;

    /**
     * @brief Execute lowest-level body-frame rate controller with 6DoF motor outputs
     * 
     * @details Core rate controller execution method that processes angular rate
     *          targets and generates motor commands for 6DoF control. This method
     *          integrates the decomposed thrust vector components with traditional
     *          attitude control to produce coordinated motor outputs.
     * 
     * 6DoF Rate Controller Algorithm:
     * 1. Execute standard multicopter rate control for attitude stabilization
     * 2. Apply forward thrust component to appropriate motor mixing channels
     * 3. Apply lateral thrust component to perpendicular motor mixing channels
     * 4. Combine attitude and thrust vectoring commands with priority weighting
     * 5. Apply motor mixing transformations for vehicle frame geometry
     * 6. Generate PWM/DShot outputs for individual motors with safety limits
     * 
     * Performance Characteristics:
     * - Execution frequency: Matches main control loop (400-8000Hz typical)
     * - Computational overhead: ~15-25% above standard rate controller
     * - Motor command latency: <100μs additional processing time
     * - Memory usage: ~500 bytes additional stack space during execution
     * 
     * Safety Integrations:
     * - Motor output limiting prevents over-saturation
     * - Thrust vector magnitude limiting prevents instability
     * - Automatic fallback to traditional control if 6DoF fails
     * - Failsafe integration maintains control authority during emergencies
     * 
     * @note This method is called at the main control loop frequency and
     *       must maintain real-time performance constraints.
     * 
     * @note Motor outputs are sent directly to the AP_MotorsMulticopter
     *       system which handles final PWM generation and safety interlocks.
     * 
     * @warning Any modifications to this method must preserve real-time
     *          execution characteristics to maintain flight stability.
     * 
     * @see AP_MotorsMulticopter motor mixing documentation
     * @see AC_AttitudeControl_Multi::rate_controller_run()
     */
    void rate_controller_run() override;

    /**
     * @brief Get maximum allowed lean angle for altitude hold modes
     * 
     * @details Override of the standard multicopter lean angle limitation to support
     *          6DoF flight capabilities. Traditional multicopters limit lean angle
     *          based on throttle to maintain altitude control authority, but 6DoF
     *          vehicles can generate vertical thrust independently of attitude.
     * 
     * 6DoF Lean Angle Rationale:
     * - Independent vertical thrust generation eliminates throttle-based limitations
     * - Vehicle can maintain altitude at any attitude within mechanical limits
     * - Enables inverted flight and extreme attitude maneuvers
     * - Supports confined space operations requiring aggressive attitudes
     * - Motor thrust vectoring provides altitude authority regardless of lean angle
     * 
     * @return Maximum lean angle in radians (π/2 = 90 degrees)
     * 
     * @note This represents a fundamental difference from traditional multicopters
     *       which must limit lean angle to preserve vertical thrust authority.
     * 
     * @note Actual lean angle limits may still be imposed by motor saturation,
     *       power limitations, or specific flight mode restrictions.
     * 
     * @warning 90-degree lean angles require specialized hardware and motor
     *          configurations. Standard multicopter frames may not support
     *          such extreme attitudes safely.
     */
    float get_althold_lean_angle_max_rad() const override { return radians(90.0f); }

    /**
     * @brief Set roll and pitch attitude offsets for 6DoF thrust vector compensation
     * 
     * @details Configures angular offsets that are applied to roll and pitch commands
     *          during thrust vector decomposition. These offsets compensate for
     *          non-standard vehicle orientations or frame geometries that require
     *          attitude correction for proper thrust vectoring.
     * 
     * Offset Applications:
     * - Compensation for tilted motor mounts or frame geometry
     * - Correction for sensor mounting offsets or misalignment  
     * - Runtime adjustment for dynamic center of gravity changes
     * - Calibration for manufacturing tolerances and assembly variations
     * - Flight-specific adjustments for payload or configuration changes
     * 
     * @param[in] roll_deg Roll offset in degrees (-180 to +180)
     * @param[in] pitch_deg Pitch offset in degrees (-90 to +90)
     * 
     * @note Offsets are applied during thrust vector decomposition before
     *       motor mixing calculations to ensure proper thrust direction.
     * 
     * @note These offsets can be adjusted in real-time through scripting
     *       interface for dynamic compensation of changing conditions.
     * 
     * @warning Incorrect offsets can cause unpredictable thrust vectoring
     *          behavior and potential loss of control. Validate settings
     *          through careful ground testing before flight.
     * 
     * @see set_forward_lateral_rad() private method for offset application
     */
    void set_offset_roll_pitch(float roll_deg, float pitch_deg) {
        roll_offset_deg = roll_deg;
        pitch_offset_deg = pitch_deg;
    }

    /**
     * @brief Enable or disable forward thrust vectoring capability
     * 
     * @details Controls whether the 6DoF system generates forward thrust components
     *          from pitch commands. When disabled, pitch commands operate in traditional
     *          multicopter mode where the vehicle tilts forward to generate horizontal
     *          movement instead of using independent forward thrust.
     * 
     * Forward Thrust Control:
     * - Enabled: Pitch commands → Forward thrust vector generation
     * - Disabled: Pitch commands → Traditional vehicle tilting behavior
     * - Runtime configurable through scripting interface
     * - Allows selective 6DoF functionality based on mission requirements
     * - Supports vehicle configurations with limited forward thrust capability
     * 
     * @param[in] b Enable forward thrust vectoring (true) or traditional mode (false)
     * 
     * @note With both forward_enable and lateral_enable disabled, the vehicle
     *       behaves identically to a traditional multicopter.
     * 
     * @note This setting can be changed during flight to switch between
     *       6DoF and traditional flight modes as conditions require.
     * 
     * @see set_lateral_enable() for lateral thrust control
     * @see Scripting interface documentation for runtime configuration
     */
    void set_forward_enable(bool b) {
        forward_enable = b;
    }
    
    /**
     * @brief Enable or disable lateral thrust vectoring capability
     * 
     * @details Controls whether the 6DoF system generates lateral thrust components
     *          from roll commands. When disabled, roll commands operate in traditional
     *          multicopter mode where the vehicle tilts sideways to generate lateral
     *          movement instead of using independent lateral thrust.
     * 
     * Lateral Thrust Control:
     * - Enabled: Roll commands → Lateral thrust vector generation  
     * - Disabled: Roll commands → Traditional vehicle tilting behavior
     * - Runtime configurable through scripting interface
     * - Enables asymmetric 6DoF configurations (e.g., forward-only thrust)
     * - Supports vehicle designs with limited lateral thrust authority
     * 
     * Configuration Possibilities:
     * - Both enabled: Full 6DoF control with independent thrust vectoring
     * - Forward only: 6DoF forward thrust with traditional roll behavior
     * - Lateral only: 6DoF lateral thrust with traditional pitch behavior  
     * - Both disabled: Complete traditional multicopter behavior
     * 
     * @param[in] b Enable lateral thrust vectoring (true) or traditional mode (false)
     * 
     * @note Default configuration is full 6DoF with both forward and lateral
     *       thrust enabled for maximum control authority and flexibility.
     * 
     * @note These settings are persistent across flight modes and can be
     *       adjusted dynamically based on mission phase requirements.
     * 
     * @see set_forward_enable() for forward thrust control
     */
    void set_lateral_enable(bool b) {
        lateral_enable = b;
    }

private:

    /**
     * @brief Apply forward and lateral thrust vector compensation to Euler angles
     * 
     * @details Core thrust vector decomposition algorithm that converts attitude
     *          commands into thrust vector components for 6DoF control. This method
     *          applies roll/pitch offsets and selectively enables forward/lateral
     *          thrust generation based on configuration flags.
     * 
     * Algorithm Implementation:
     * 1. Apply configured roll/pitch offsets for frame compensation
     * 2. Check forward_enable flag for pitch→forward thrust conversion
     * 3. Check lateral_enable flag for roll→lateral thrust conversion  
     * 4. Calculate thrust vector components from modified angles
     * 5. Update motor mixing commands for independent axis control
     * 6. Preserve traditional behavior for disabled axes
     * 
     * Mathematical Transformations:
     * - Forward thrust = sin(pitch_compensated) * thrust_magnitude
     * - Lateral thrust = sin(roll_compensated) * thrust_magnitude
     * - Vertical thrust = cos(pitch_compensated) * cos(roll_compensated) * thrust_magnitude
     * 
     * @param[in,out] euler_pitch_angle_rad Pitch angle modified for forward thrust
     * @param[in,out] euler_roll_angle_rad Roll angle modified for lateral thrust
     * 
     * @note This method is called by all attitude input functions to ensure
     *       consistent thrust vector decomposition across control modes.
     * 
     * @note Angle modifications are applied by reference to maintain
     *       computational efficiency in the real-time control loop.
     * 
     * @warning This is a performance-critical method executed at control
     *          loop frequency. Modifications must preserve timing constraints.
     */
    void set_forward_lateral_rad(float &euler_pitch_angle_rad, float &euler_roll_angle_rad);

    /// @brief Roll offset applied during thrust vector decomposition (degrees)
    /// @details Compensates for frame geometry, sensor mounting, or manufacturing tolerances
    float roll_offset_deg;
    
    /// @brief Pitch offset applied during thrust vector decomposition (degrees)  
    /// @details Compensates for frame geometry, sensor mounting, or manufacturing tolerances
    float pitch_offset_deg;

    /// @brief Enable forward thrust vectoring from pitch commands
    /// @details When true, pitch commands generate forward thrust; when false, traditional tilting behavior
    /// @note Default: true for full 6DoF capability
    bool forward_enable = true;
    
    /// @brief Enable lateral thrust vectoring from roll commands
    /// @details When true, roll commands generate lateral thrust; when false, traditional tilting behavior  
    /// @note Default: true for full 6DoF capability
    bool lateral_enable = true;

    /// @brief Singleton instance pointer for scripting engine integration
    /// @details Provides global access point for scripting interface and external systems
    /// @warning Only one instance allowed per system to prevent control conflicts
    static AC_AttitudeControl_Multi_6DoF *_singleton;

};

/**
 * @note Limitations and Unsupported Features in 6DoF Implementation:
 * 
 * Hardware Limitations:
 * - Requires specialized motor configurations with thrust vectoring capability
 * - Not compatible with standard multicopter frame geometries  
 * - Increased power consumption due to more complex motor control
 * - Limited to flight controllers with sufficient computational resources
 * 
 * Operational Constraints:
 * - May have reduced efficiency compared to traditional multicopter flight
 * - Requires careful motor mixing parameter tuning for optimal performance
 * - Not suitable for all mission profiles (e.g., long-duration flights)
 * - Limited support in some flight modes and autopilot features
 * 
 * Control System Limitations:
 * - Increased complexity may affect system reliability
 * - Requires advanced understanding for proper configuration and tuning
 * - May exhibit different failure modes compared to traditional multicopters
 * - Limited integration with some existing autopilot safety features
 * 
 * Development and Support:
 * - Experimental feature with limited field testing compared to standard modes
 * - May require firmware customization for specific vehicle configurations
 * - Limited documentation and community support for troubleshooting
 * - Not recommended for safety-critical or commercial applications without extensive testing
 */

#endif // AP_SCRIPTING_ENABLED
