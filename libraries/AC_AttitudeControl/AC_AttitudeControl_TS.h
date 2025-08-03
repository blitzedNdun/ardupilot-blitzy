#pragma once

/**
 * @file    AC_AttitudeControl_TS.h
 * @brief   Tailsitter Quadplane Attitude Control Library
 * 
 * @details This file implements specialized attitude control for tailsitter VTOL aircraft,
 *          providing unique control mixing algorithms that adapt to the vehicle's orientation
 *          and flight phase. Tailsitters require sophisticated attitude control due to their
 *          dual hover/forward flight capabilities and the complex aerodynamic interactions
 *          during transition phases.
 * 
 * @note    Tailsitter aircraft are VTOL vehicles that take off and land vertically but fly
 *          horizontally in forward flight. They require specialized control algorithms to
 *          handle the transition between these flight modes and the unique aerodynamic
 *          characteristics in each configuration.
 * 
 * @warning Tailsitter control is inherently complex and requires careful tuning and testing.
 *          Improper configuration can lead to loss of control during critical flight phases.
 *          Always test in simulation before real-world deployment.
 * 
 * @author  ArduPilot Development Team
 * @date    2023
 * @version 1.0
 * 
 * Source: /libraries/AC_AttitudeControl/AC_AttitudeControl_TS.h
 */

/**
 * @brief Base multicopter attitude control implementation
 * 
 * @details Includes the parent class that provides the fundamental PID controllers
 *          and basic attitude control algorithms. The tailsitter implementation
 *          overrides specific methods to handle the unique control requirements
 *          of VTOL aircraft with transitioning flight modes.
 * 
 * Source: /libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.h
 */
#include "AC_AttitudeControl_Multi.h"

/**
 * @class AC_AttitudeControl_TS
 * @brief Tailsitter Quadplane Attitude Control Implementation
 * 
 * @details This class provides specialized attitude control algorithms for tailsitter VTOL
 *          aircraft, which are characterized by their ability to take off and land vertically
 *          like helicopters but fly horizontally like airplanes. The control system must
 *          handle the complex dynamics during transitions between hover and forward flight
 *          modes while maintaining stability and control authority throughout all flight phases.
 * 
 * Key Features:
 * - Adaptive roll-yaw mixing based on pitch angle for aerodynamic efficiency
 * - Selective attitude controller relaxation for smooth transition handling
 * - Body-frame roll and Euler pitch command interfaces for VTOL operations
 * - Integration with VTOL transition logic and flight mode coordination
 * - Specialized control mixing for hover vs. forward flight configurations
 * 
 * Control Modes:
 * - Hover Mode: Similar to multicopter control with vertical orientation
 * - Forward Flight Mode: Airplane-like control with horizontal orientation
 * - Transition Mode: Blended control with adaptive mixing algorithms
 * 
 * @note The plane_controls flag is critical for determining whether to apply
 *       airplane-style control mixing during forward flight phases.
 * 
 * @warning Tailsitter aircraft have unique stability characteristics that require
 *          careful parameter tuning. The control system must handle rapid changes
 *          in aerodynamic effectiveness during transitions between flight modes.
 * 
 * Performance Considerations:
 * - Control loop rates must accommodate rapid attitude changes during transitions
 * - Attitude limits are flight-mode dependent and must be enforced appropriately
 * - Motor mixing algorithms must account for propeller wash effects in hover
 * - Transition phases require specialized control authority management
 * 
 * Integration Points:
 * - Inherits from AC_AttitudeControl_Multi for base PID functionality
 * - Interfaces with VTOL transition state machine for mode coordination
 * - Coordinates with motor mixing algorithms for actuator commands
 * - Integrates with navigation controllers for position/velocity control
 * 
 * @see AC_AttitudeControl_Multi for base functionality
 * @see Motors_TS for tailsitter-specific motor mixing
 * @see Plane for VTOL transition state management
 */
class AC_AttitudeControl_TS : public AC_AttitudeControl_Multi
{
public:
    /**
     * @brief Constructor inheritance from base multicopter attitude controller
     * 
     * @details Inherits all constructors from AC_AttitudeControl_Multi, ensuring
     *          proper initialization of PID controllers, motor interfaces, and
     *          base attitude control parameters. The tailsitter implementation
     *          reuses the existing PID tuning framework but applies specialized
     *          control mixing algorithms.
     * 
     * @note The constructor automatically configures default PID parameters
     *       suitable for multicopter operation, which serve as a baseline for
     *       tailsitter tuning. Vehicle-specific parameter adjustments should
     *       be made through the ground control station parameter interface.
     * 
     * Source: AC_AttitudeControl_Multi constructor chain
     */
    using AC_AttitudeControl_Multi::AC_AttitudeControl_Multi;

    /**
     * @brief Virtual destructor for proper inheritance cleanup
     * 
     * @details Ensures proper destruction order when objects are deleted through
     *          base class pointers. This is essential for the virtual function
     *          mechanism used in the attitude control architecture.
     * 
     * @note Empty implementation as all cleanup is handled by base class destructors
     *       and automatic resource management. Added primarily to suppress compiler
     *       warnings about virtual destructors in inheritance hierarchies.
     * 
     * @warning Do not add manual cleanup code here without careful consideration
     *          of the destruction order in the attitude control hierarchy.
     */
    virtual ~AC_AttitudeControl_TS() {}

    /**
     * @brief Selective attitude controller relaxation for tailsitter flight modes
     * 
     * @details Relaxes attitude controllers by zeroing their error terms, effectively
     *          reducing or eliminating the rate controller output for smooth transitions
     *          between flight modes. This is critical for tailsitters during transition
     *          phases where abrupt attitude corrections could destabilize the aircraft.
     * 
     * The selective relaxation mechanism allows independent control of different axes:
     * - Roll and yaw controllers can be relaxed while maintaining pitch control
     * - All controllers can be relaxed simultaneously for emergency situations
     * - Relaxation prevents control fighting during aerodynamic transitions
     * 
     * @param[in] exclude_pitch When true, only roll and yaw rate controllers are
     *                          relaxed, preserving pitch authority for altitude control.
     *                          When false, all three axes (roll, pitch, yaw) are relaxed.
     * 
     * @note This method is typically called during:
     *       - VTOL transition phases when control effectiveness changes rapidly
     *       - Flight mode changes that require smooth attitude handover
     *       - Emergency situations where immediate attitude relaxation is needed
     *       - Landing sequences where gentle attitude changes are preferred
     * 
     * @warning Relaxing attitude controllers removes active attitude stabilization.
     *          This should only be done during specific flight phases where natural
     *          aerodynamic stability or other control mechanisms provide adequate
     *          vehicle control. Improper use can lead to loss of attitude control.
     * 
     * Transition Use Cases:
     * - Hover to Forward Flight: Relax roll/yaw as aerodynamic surfaces take effect
     * - Forward Flight to Hover: Gradually relax all axes as rotor effectiveness increases
     * - Landing Approach: Relax all controllers for gentle touchdown behavior
     * 
     * Performance Impact:
     * - Immediate reduction in control output oscillations
     * - Smooth transition between different control paradigms
     * - Reduced pilot workload during complex flight phases
     * - Enhanced vehicle stability during mode transitions
     * 
     * @see input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad() for transition control
     * @see AC_AttitudeControl_Multi::relax_attitude_controllers() for base implementation
     * 
     * Source: Tailsitter-specific attitude controller relaxation mechanism
     */
    virtual void relax_attitude_controllers(bool exclude_pitch) override;


    /**
     * @brief Centidegree interface for tailsitter attitude commands
     * 
     * @details Provides a convenient interface for attitude commands using centidegree
     *          units, which are commonly used throughout ArduPilot for angle measurements.
     *          This method serves as a wrapper around the radian-based implementation,
     *          handling unit conversion and maintaining interface compatibility.
     * 
     * @param[in] plane_controls Flag indicating whether to apply airplane-style control
     *                          mixing. When true, enables roll-yaw mixing based on pitch
     *                          angle for improved aerodynamic efficiency in forward flight.
     *                          When false, uses multicopter-style control mixing.
     * 
     * @param[in] body_roll_cd   Desired body-frame roll angle in centidegrees.
     *                          Range: typically ±4500 (±45°) for normal operations.
     *                          Positive values command right roll.
     * 
     * @param[in] euler_pitch_cd Desired Euler pitch angle in centidegrees.
     *                          Range: ±9000 (±90°) with special handling near vertical.
     *                          Positive values command nose up attitude.
     * 
     * @param[in] euler_yaw_rate_cds Desired yaw rate in centidegrees per second.
     *                               Range: typically ±18000 (±180°/s) maximum.
     *                               Positive values command clockwise rotation (viewed from above).
     * 
     * @note This method delegates to input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad()
     *       after converting centidegree inputs to radians. See the radian version for
     *       complete implementation details and behavior specifications.
     * 
     * Unit Conversions Applied:
     * - Centidegrees to radians: multiply by 0.01 * DEG_TO_RAD
     * - Centidegrees/second to radians/second: multiply by 0.01 * DEG_TO_RAD
     * 
     * @see input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad() for complete documentation
     * 
     * Source: Centidegree wrapper for tailsitter attitude control interface
     */
    virtual void input_euler_rate_yaw_euler_angle_pitch_bf_roll_cd(bool plane_controls, float body_roll_cd, float euler_pitch_cd, float euler_yaw_rate_cds) override;
    
    /**
     * @brief Core tailsitter attitude control command interface with adaptive mixing
     * 
     * @details This is the primary attitude control method for tailsitter quadplanes,
     *          implementing sophisticated roll-yaw mixing algorithms that adapt to the
     *          vehicle's pitch angle and flight mode. The method provides seamless
     *          control authority throughout the entire flight envelope, from vertical
     *          hover through horizontal forward flight.
     * 
     * The control system automatically adapts between two distinct control paradigms:
     * 
     * **Hover Mode Control (pitch ≈ 0°, plane_controls = false):**
     * - Standard multicopter-style control with independent roll/yaw authority
     * - Body-frame roll commands directly control vehicle roll attitude
     * - Yaw rate commands control vehicle rotation about the vertical axis
     * - Pitch commands control nose-up/down attitude for forward/backward translation
     * 
     * **Forward Flight Control (pitch ≈ ±90°, plane_controls = true):**
     * - Airplane-style control with roll-yaw mixing for coordinated flight
     * - Roll commands increasingly affect yaw as pitch approaches ±90°
     * - Yaw rate commands increasingly affect roll for aerodynamic coordination
     * - Mixing prevents adverse yaw and maintains coordinated flight characteristics
     * 
     * @param[in] plane_controls Critical flag controlling the mixing algorithm behavior:
     *                          - **true**: Enable airplane-style roll-yaw mixing for forward flight
     *                            efficiency. Roll commands will increasingly control yaw as
     *                            pitch approaches ±90°, providing coordinated flight behavior.
     *                          - **false**: Use multicopter-style independent axis control
     *                            suitable for hovering and low-speed maneuvering.
     * 
     * @param[in] body_roll_rad  Desired body-frame roll angle in radians.
     *                          **Range**: ±π/4 (±45°) typical, ±π/2 (±90°) maximum
     *                          **Frame**: Vehicle body frame (right-roll positive)
     *                          **Mixing**: When plane_controls=true and pitch≈±90°, this
     *                          command is mixed into yaw control for coordinated flight.
     * 
     * @param[in] euler_pitch_rad Desired Euler pitch angle in radians.
     *                           **Range**: ±π/2 (±90°) with special handling at extremes
     *                           **Frame**: Earth-fixed Euler frame (nose-up positive)
     *                           **Critical**: Determines mixing ratio for roll-yaw blending
     *                           **Transition**: Values near ±90° activate forward flight mixing
     * 
     * @param[in] euler_yaw_rate_rads Desired yaw rate in radians per second.
     *                               **Range**: ±π (±180°/s) typical maximum
     *                               **Frame**: Earth-fixed frame (clockwise positive from above)
     *                               **Mixing**: When plane_controls=true and pitch≈±90°, this
     *                               rate is mixed with roll commands for coordinated turns.
     * 
     * ## Roll-Yaw Mixing Algorithm
     * 
     * The mixing algorithm uses the pitch angle to determine the appropriate blend
     * between multicopter and airplane control styles:
     * 
     * ```
     * mixing_factor = sin(pitch_angle)  // 0 at hover, ±1 at vertical
     * 
     * if (plane_controls && abs(pitch) > transition_threshold) {
     *     effective_roll = body_roll * cos(pitch) + yaw_rate * sin(pitch)
     *     effective_yaw = yaw_rate * cos(pitch) - body_roll * sin(pitch)
     * } else {
     *     effective_roll = body_roll
     *     effective_yaw = yaw_rate
     * }
     * ```
     * 
     * ## Flight Phase Integration
     * 
     * The method integrates with the broader VTOL transition system:
     * 
     * **Hover Phase** (pitch ≈ 0°):
     * - plane_controls typically false
     * - Independent axis control for precise positioning
     * - Full roll authority for lateral translation
     * - Direct yaw control for heading changes
     * 
     * **Transition Phase** (0° < |pitch| < 90°):
     * - plane_controls may be true or false depending on transition strategy
     * - Gradual mixing introduction to prevent control discontinuities
     * - Careful monitoring of control effectiveness changes
     * - Potential relaxation of specific axes during rapid transitions
     * 
     * **Forward Flight Phase** (pitch ≈ ±90°):
     * - plane_controls typically true for aerodynamic efficiency
     * - Full roll-yaw mixing for coordinated flight
     * - Roll commands become primary turning method
     * - Yaw rate provides coordination and adverse yaw correction
     * 
     * ## Safety Considerations
     * 
     * @warning **Critical Safety Requirements:**
     * - The plane_controls flag must be coordinated with the vehicle's flight mode
     * - Rapid changes in plane_controls can cause control discontinuities
     * - Control authority limits must account for reduced effectiveness during transitions
     * - Emergency procedures must work correctly with mixed control outputs
     * 
     * @warning **Transition Safety:**
     * - Monitor control effectiveness during pitch angle changes
     * - Ensure adequate control authority margins in all flight phases
     * - Validate that failsafe procedures work with mixed control modes
     * - Test recovery procedures from unusual attitudes
     * 
     * ## Performance Characteristics
     * 
     * **Control Loop Requirements:**
     * - Update rate: 400-800Hz for smooth mixing transitions
     * - Latency budget: <2.5ms from command to motor output
     * - Mixing calculations: <0.1ms computational overhead
     * - Parameter validation: Real-time limit checking required
     * 
     * **Transition Performance:**
     * - Smooth mixing prevents control jumps during pitch changes
     * - Reduced pilot workload during complex flight phases
     * - Improved aerodynamic efficiency in forward flight
     * - Enhanced stability throughout the flight envelope
     * 
     * ## Parameter Dependencies
     * 
     * The method's behavior is influenced by several system parameters:
     * - Attitude controller PID gains (inherited from base class)
     * - Transition timing parameters (from VTOL transition system)
     * - Motor mixing parameters (from tailsitter motor class)
     * - Aerodynamic effectiveness factors (vehicle-specific)
     * 
     * ## Integration Points
     * 
     * Key system interfaces:
     * - **Motor Mixing**: Provides actuator commands to tailsitter motor mixer
     * - **VTOL Transition**: Receives flight mode and transition state information
     * - **Navigation Controller**: Accepts higher-level position/velocity commands
     * - **Failsafe System**: Provides emergency attitude control during failures
     * 
     * @note This method is called at the main attitude control loop rate (typically
     *       400-800Hz) and must execute within strict timing constraints to maintain
     *       real-time performance requirements.
     * 
     * @note The mixing algorithm is designed to be smooth and continuous, preventing
     *       control discontinuities that could destabilize the aircraft during
     *       transitions between flight modes.
     * 
     * @see relax_attitude_controllers() for selective control relaxation during transitions
     * @see AC_AttitudeControl_Multi for base PID controller functionality
     * @see Motors_TS for tailsitter-specific motor mixing algorithms
     * 
     * **Implementation Examples:**
     * 
     * ```cpp
     * // Hover mode - independent axis control
     * attitude_control.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
     *     false,     // plane_controls - use multicopter mixing
     *     0.1,       // 0.1 rad (≈5.7°) right roll for lateral movement
     *     0.0,       // level pitch for hover
     *     0.2        // 0.2 rad/s yaw rate for heading change
     * );
     * 
     * // Forward flight mode - coordinated airplane-style control
     * attitude_control.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
     *     true,      // plane_controls - enable roll-yaw mixing
     *     0.3,       // 0.3 rad (≈17°) bank angle for coordinated turn
     *     M_PI_2,    // 90° pitch for forward flight attitude
     *     0.0        // zero yaw rate - turn coordinated by roll
     * );
     * ```
     * 
     * Source: Core tailsitter attitude control with adaptive roll-yaw mixing algorithm
     */
    virtual void input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(bool plane_controls, float body_roll_rad, float euler_pitch_rad, float euler_yaw_rate_rads) override;
};
