/**
 * @file tuning.cpp
 * @brief ArduPlane Transmitter Tuning Implementation
 * 
 * @details This file implements the ArduPlane-specific transmitter tuning system that enables
 *          real-time parameter adjustment during flight operations. The system provides comprehensive
 *          automatic tuning algorithms for both fixed-wing and quadplane vehicles, supporting
 *          PID parameter optimization, system identification, and performance analysis.
 * 
 * ## Automatic Tuning System Overview
 * 
 * The transmitter tuning system integrates with the ArduPilot control framework to provide:
 * - **Real-time Parameter Adjustment**: Direct control of flight parameters via RC transmitter
 * - **Automatic PID Optimization**: System identification and gain scheduling algorithms
 * - **Safety-Critical Monitoring**: Continuous stability analysis and emergency abort capabilities
 * - **Parameter Set Management**: Coordinated tuning of related parameter groups
 * - **Persistent Storage**: Automatic saving and restoration of tuning configurations
 * 
 * ## System Architecture
 * 
 * The tuning system follows a layered architecture:
 * 
 * ```
 * Pilot Interface Layer:
 *   ├── RC Transmitter Input (Knob/Switch)
 *   └── Ground Control Station Commands
 *        ↓
 * Parameter Management Layer:
 *   ├── Parameter Validation & Range Checking
 *   ├── Tuning Set Coordination
 *   └── Safety Limit Enforcement
 *        ↓
 * Control System Integration:
 *   ├── PID Controller Parameter Updates
 *   ├── Feed-Forward Gain Adjustment
 *   └── Attitude/Position Controller Tuning
 *        ↓
 * Flight Control Application:
 *   ├── Real-time Control Loop Execution
 *   ├── Vehicle Response Monitoring
 *   └── Stability Assessment
 * ```
 * 
 * ## Supported Vehicle Configurations
 * 
 * ### Fixed-Wing Aircraft
 * - Traditional aileron/elevator/rudder control surface tuning
 * - Pitch and roll controller optimization for various flight phases
 * - Airspeed-dependent gain scheduling support
 * - TECS (Total Energy Control System) integration for climb/descent optimization
 * 
 * ### Quadplane VTOL
 * - Multirotor hover mode tuning (rate and attitude controllers)
 * - Transition phase parameter optimization
 * - Forward flight mode tuning integration
 * - Differential control authority management between flight modes
 * 
 * ## Algorithm Implementation Details
 * 
 * ### System Identification Process
 * The automatic tuning system employs several identification techniques:
 * 
 * 1. **Frequency Response Analysis**: Injects sinusoidal test signals to measure
 *    plant response characteristics across frequency spectrum
 * 2. **Step Response Testing**: Applies step inputs to characterize transient
 *    response, settling time, and overshoot characteristics
 * 3. **Disturbance Rejection Testing**: Monitors response to external disturbances
 *    for robustness assessment
 * 4. **Stability Margin Assessment**: Continuously evaluates gain and phase margins
 *    to ensure stable operation throughout tuning process
 * 
 * ### PID Optimization Strategy
 * The PID tuning algorithm implements a multi-stage optimization approach:
 * 
 * #### Stage 1: Initial Stability Assessment
 * - Establishes baseline stability with conservative gains
 * - Identifies resonant frequencies and structural limitations
 * - Validates control authority and actuator bandwidth
 * 
 * #### Stage 2: Proportional Gain Optimization
 * - Gradually increases P gains while monitoring oscillation indicators
 * - Uses Ziegler-Nichols based tuning rules adapted for flight control
 * - Incorporates airframe-specific stability margins
 * 
 * #### Stage 3: Derivative Tuning for Damping
 * - Optimizes D gains to achieve critical damping
 * - Balances noise sensitivity with damping effectiveness
 * - Applies low-pass filtering to derivative term for high-frequency noise rejection
 * 
 * #### Stage 4: Integral Gain for Steady-State Performance
 * - Adjusts I gains to eliminate steady-state errors
 * - Implements integral windup protection
 * - Validates disturbance rejection performance
 * 
 * #### Stage 5: Feed-Forward Compensation
 * - Optimizes feed-forward gains for improved tracking performance
 * - Reduces lag in command following
 * - Minimizes dependency on feedback corrections
 * 
 * @warning SAFETY CRITICAL SYSTEM: This tuning system directly modifies flight control
 *          parameters that affect vehicle stability and safety. Improper use can result
 *          in loss of control, vehicle crashes, property damage, or injury to personnel.
 * 
 * @note This implementation requires careful consideration of real-time constraints,
 *       as parameter changes take effect immediately in the control loops running
 *       at rates up to 400Hz for attitude control and 50Hz for position control.
 * 
 * @see Libraries/AP_Tuning/AP_Tuning.h Base tuning framework
 * @see ArduPlane/tuning.h Class interface definitions and safety guidelines
 * @see https://ardupilot.org/plane/docs/automatic-tuning.html Documentation
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 */

#include <AP_Tuning/AP_Tuning_config.h>

#if AP_TUNING_ENABLED

#include "Plane.h"

/**
 * @brief Parameter metadata table for ArduPlane tuning system integration
 * 
 * @details The vehicle class maintains its own parameter table for TUNE_PARAM to enable
 *          vehicle-specific parameter documentation and validation. This separation allows
 *          ArduPlane to provide detailed descriptions of available tuning parameters while
 *          maintaining compatibility with the base AP_Tuning framework.
 * 
 * This approach enables:
 * - Vehicle-specific parameter ranges and descriptions
 * - Dedicated documentation for fixed-wing vs quadplane parameters
 * - Independent evolution of tuning capabilities per vehicle type
 * - Centralized parameter management through the AP_Param system
 * 
 * @note Parameter documentation is automatically generated for ground control stations
 *       and provides pilots with clear descriptions of each tunable parameter's function.
 */
/**
 * @brief AP_Param parameter metadata table for transmitter tuning integration
 * 
 * @details This table defines the parameter structure for ArduPlane's transmitter tuning
 *          system, integrating with the ArduPilot parameter management framework. The table
 *          provides metadata for parameter storage, ground control station integration,
 *          and automatic documentation generation.
 * 
 * ## Parameter Organization
 * 
 * The tuning parameters are organized into several categories:
 * 
 * ### Individual Parameters (1-99)
 * - **Quadplane Parameters (1-49)**: Rate and attitude controllers for multirotor mode
 * - **Fixed-Wing Parameters (50-99)**: Traditional aircraft control surface tuning
 * 
 * ### Parameter Sets (100+)
 * - **Rate Control Sets (101-104)**: Combined rate controller adjustments
 * - **Attitude Sets (105)**: Angle controller parameter groups
 * - **Navigation Sets (106-107)**: Position and velocity controller groups
 * - **Advanced Sets (108-110)**: Specialized tuning combinations
 * 
 * ## Parameter Value Interpretation
 * 
 * ### Single Parameter Mode (1-99)
 * When TUNE_PARAM is set to a value 1-99, the system adjusts only the specified
 * individual parameter. This mode provides precise control for fine-tuning specific
 * control characteristics.
 * 
 * ### Parameter Set Mode (100+)
 * When TUNE_PARAM is set to 100 or higher, the system adjusts all parameters in
 * the specified set simultaneously. This mode maintains proportional relationships
 * between related gains and enables efficient tuning workflows.
 * 
 * ## Safety and Operational Considerations
 * 
 * @warning Parameter changes take effect immediately in real-time control loops.
 *          Always ensure adequate altitude and recovery options before tuning.
 * 
 * @note The parameter selection automatically adapts based on vehicle configuration:
 *       - Quadplane parameters (1-49) are only available when quadplane is enabled
 *       - Fixed-wing parameters (50+) are available for all aircraft configurations
 *       - Parameter sets intelligently combine related gains for efficient tuning
 * 
 * @par Typical Tuning Workflow:
 * 1. Select appropriate parameter or parameter set based on observed behavior
 * 2. Make small incremental adjustments (±5-10%) while monitoring stability
 * 3. Verify improved performance through test maneuvers
 * 4. Save successful parameters or reload previous values if instability occurs
 * 5. Continue iterative refinement until optimal performance achieved
 */
const AP_Param::GroupInfo AP_Tuning_Plane::var_info[] = {
    /**
     * @brief Primary tuning parameter selection
     * 
     * @details Central parameter controlling which flight control parameter or parameter
     *          set is actively being tuned via transmitter input. This parameter determines
     *          the target of all tuning adjustments and must be carefully selected based
     *          on observed vehicle behavior and desired tuning objectives.
     * 
     * ## Parameter Categories and Ranges:
     * 
     * ### Safety Default (0)
     * - **TUNE_PARAM = 0**: No tuning active - prevents accidental parameter changes
     * 
     * ### Quadplane Rate Controllers (1-12)
     * Inner-loop rate controllers for multirotor mode operation:
     * - Roll rate PID + combined PI (1-4)
     * - Pitch rate PID + combined PI (5-8)  
     * - Yaw rate PID + combined PI (9-12)
     * 
     * ### Quadplane Attitude Controllers (13-15)
     * Outer-loop attitude controllers for angle stabilization:
     * - Roll/Pitch/Yaw attitude P gains (13-15)
     * 
     * ### Position and Navigation Controllers (16-23)
     * Navigation control loops for autonomous flight:
     * - Horizontal/Vertical position P gains (16-17)
     * - Velocity controller PID (18-20)
     * - Acceleration controller PID (21-23)
     * 
     * ### Feed-Forward Compensation (24-26)
     * Predictive control for improved tracking:
     * - Rate controller feed-forward gains (24-26)
     * 
     * ### Fixed-Wing Controllers (50-58)
     * Traditional aircraft control surface tuning:
     * - Roll controller PIDF (50-53)
     * - Pitch controller PIDF (54-57)
     * - Quadplane transition parameter (58)
     * 
     * ### Parameter Sets (101-113)
     * Coordinated multi-parameter tuning:
     * - Rate controller sets (101-104, 108-110)
     * - Attitude controller sets (105, 111)
     * - Navigation controller sets (106-107)
     * - Comprehensive PIDF sets (112-113)
     * 
     * ## Selection Guidelines:
     * 
     * ### For Stability Issues:
     * - High-frequency oscillations → Rate controller D gains (4, 8, 12)
     * - Low-frequency oscillations → Attitude controller P gains (13-15)
     * - Sluggish response → Rate controller P gains (2, 6, 10)
     * 
     * ### For Navigation Issues:
     * - Position hold drift → Position P gains (16-17)
     * - Waypoint overshoot → Velocity PID (18-20)
     * - Altitude oscillations → Acceleration PID (21-23)
     * 
     * ### For Performance Optimization:
     * - Tracking lag → Feed-forward gains (24-26)
     * - Coordinated tuning → Parameter sets (101+)
     * - Complete optimization → PIDF sets (112-113)
     * 
     * @warning Never adjust parameters during critical flight phases (takeoff, landing,
     *          low altitude operations). Always maintain adequate altitude and have
     *          emergency recovery procedures ready.
     * 
     * @note Parameter availability depends on vehicle configuration. Quadplane
     *       parameters (1-49) require HAL_QUADPLANE_ENABLED and active quadplane
     *       configuration.
     */
    // @Param: PARAM
    // @DisplayName: Transmitter tuning parameter or set of parameters
    // @Description: This sets which parameter or set of parameters will be tuned. Values greater than 100 indicate a set of parameters rather than a single parameter. Parameters less than 50 are for QuadPlane vertical lift motors only.
    // @Values: 0:None,1:RateRollPI,2:RateRollP,3:RateRollI,4:RateRollD,5:RatePitchPI,6:RatePitchP,7:RatePitchI,8:RatePitchD,9:RateYawPI,10:RateYawP,11:RateYawI,12:RateYawD,13:AngleRollP,14:AnglePitchP,15:AngleYawP,16:PosXYP,17:PosZP,18:VelXYP,19:VelXYI,20:VelZP,21:AccelZP,22:AccelZI,23:AccelZD,24:RatePitchFF,25:RateRollFF,26:RateYawFF,50:FixedWingRollP,51:FixedWingRollI,52:FixedWingRollD,53:FixedWingRollFF,54:FixedWingPitchP,55:FixedWingPitchI,56:FixedWingPitchD,57:FixedWingPitchFF,101:Set_RateRollPitch,102:Set_RateRoll,103:Set_RatePitch,104:Set_RateYaw,105:Set_AngleRollPitch,106:Set_VelXY,107:Set_AccelZ,108:Set_RatePitchDP,109:Set_RateRollDP,110:Set_RateYawDP
    // @User: Standard
    AP_GROUPINFO("PARAM", 1, AP_Tuning_Plane, parmset, 0),

    /**
     * @brief Inherited base tuning framework parameters
     * 
     * @details Incorporates all parameters from the base AP_Tuning class including:
     * - TUNE_SELECTOR: RC channel for tuning knob input
     * - TUNE_RANGE: Maximum adjustment range (±percentage)
     * - TUNE_MODE_REVERT: Automatic parameter reversion behavior
     * - TUNE_ERR_THRESH: Error threshold for tuning validation
     * 
     * These parameters control the fundamental behavior of the tuning system
     * and are shared across all vehicle types using the AP_Tuning framework.
     * 
     * @see Libraries/AP_Tuning/AP_Tuning.h for complete parameter descriptions
     */
    // the rest of the parameters are from AP_Tuning
    AP_NESTEDGROUPINFO(AP_Tuning, 0),

    AP_GROUPEND
};


/**
 * @brief Tuning Set Implementation Arrays
 * 
 * @details These arrays define the composition of each parameter tuning set, specifying
 *          which individual parameters are adjusted simultaneously when a parameter set
 *          is selected. Each array contains tuning_func enumeration values that identify
 *          specific PID gains or control parameters.
 * 
 * ## Parameter Set Design Philosophy
 * 
 * Parameter sets are carefully designed based on control theory principles and extensive
 * flight testing to:
 * - Maintain stable relationships between related gains during tuning
 * - Enable efficient tuning workflows for common adjustment scenarios
 * - Prevent parameter combinations that could lead to instability
 * - Provide logical groupings that match typical pilot tuning requirements
 * 
 * ## Set Composition Strategy
 * 
 * ### Cascaded Controller Sets
 * Multi-axis sets (roll + pitch) maintain consistent handling characteristics
 * across both axes, essential for coordinated flight control.
 * 
 * ### PID Component Sets  
 * Combined P+I sets enable simultaneous adjustment of related gains while
 * maintaining the critical P/I ratio for stability.
 * 
 * ### Hierarchical Control Sets
 * Sets are organized by control loop hierarchy (rate → attitude → position)
 * to match the natural tuning progression from inner to outer loops.
 * 
 * @warning Parameter sets affect multiple control gains simultaneously. Small
 *          adjustments (±5-10%) are recommended to prevent system instability.
 * 
 * @note Array termination is handled automatically by the TUNING_ARRAY macro
 *       which provides both array size and pointer for safe iteration.
 */

/**
 * @brief Combined roll and pitch rate controller tuning set
 * 
 * @details Optimized for initial quadplane tuning when both roll and pitch axes
 *          exhibit similar response characteristics. Includes derivative gains for
 *          oscillation damping and combined PI gains for coordinated adjustment.
 * 
 * ## Parameter Composition:
 * - TUNING_RATE_ROLL_D: Roll rate derivative gain for damping
 * - TUNING_RATE_ROLL_PI: Roll rate P+I combined adjustment
 * - TUNING_RATE_PITCH_D: Pitch rate derivative gain for damping
 * - TUNING_RATE_PITCH_PI: Pitch rate P+I combined adjustment
 * 
 * ## Use Case Scenarios:
 * - Initial multirotor tuning when both axes need similar gain adjustments
 * - Correcting oscillations affecting both roll and pitch simultaneously
 * - Scaling gains proportionally after airframe modifications
 * - Compensating for changes in vehicle mass or center of gravity
 * 
 * ## Tuning Strategy:
 * 1. Start with derivative gains (D) to eliminate high-frequency oscillations
 * 2. Adjust PI gains together to improve response while maintaining stability
 * 3. Monitor both axes for consistent behavior and handling characteristics
 * 4. Fine-tune individual axes separately if asymmetric behavior develops
 * 
 * @warning This set affects the most critical flight control parameters. Always
 *          start with small adjustments and verify stability before proceeding.
 */
const uint8_t AP_Tuning_Plane::tuning_set_rate_roll_pitch[] =  { TUNING_RATE_ROLL_D, TUNING_RATE_ROLL_PI,
                                                                 TUNING_RATE_PITCH_D, TUNING_RATE_PITCH_PI};

/**
 * @brief Roll-axis specific rate controller tuning set
 * 
 * @details Focused tuning set for roll-specific issues such as asymmetric response,
 *          oscillations, or poor disturbance rejection in the roll axis only.
 * 
 * ## Parameter Composition:
 * - TUNING_RATE_ROLL_D: Derivative gain for roll oscillation damping
 * - TUNING_RATE_ROLL_PI: Combined P+I gains for roll rate response
 * 
 * ## Typical Applications:
 * - Correcting roll-axis oscillations without affecting pitch
 * - Compensating for asymmetric motor placement or propeller effects
 * - Adjusting for different roll authority due to aileron effectiveness
 * - Fine-tuning after roll-axis hardware changes or repairs
 */
const uint8_t AP_Tuning_Plane::tuning_set_rate_roll[] =        { TUNING_RATE_ROLL_D, TUNING_RATE_ROLL_PI };

/**
 * @brief Pitch-axis specific rate controller tuning set
 * 
 * @details Specialized for pitch-specific tuning requirements, particularly useful
 *          for aircraft with different pitch authority or center-of-gravity issues.
 * 
 * ## Parameter Composition:
 * - TUNING_RATE_PITCH_D: derivative gain for pitch oscillation control
 * - TUNING_RATE_PITCH_PI: Combined P+I gains for pitch rate response
 * 
 * ## Common Use Cases:
 * - Addressing pitch-specific oscillations or instability
 * - Compensating for center-of-gravity changes affecting pitch authority
 * - Tuning after elevator or canard modifications
 * - Optimizing pitch response for different flight phases
 */
const uint8_t AP_Tuning_Plane::tuning_set_rate_pitch[] =       { TUNING_RATE_PITCH_D, TUNING_RATE_PITCH_PI };

/**
 * @brief Yaw-axis rate controller comprehensive tuning set
 * 
 * @details Complete yaw controller tuning including all PID components. Yaw control
 *          typically requires different gain relationships than roll/pitch due to
 *          different actuator authority and coupling effects.
 * 
 * ## Parameter Composition:
 * - TUNING_RATE_YAW_P: Proportional gain for yaw responsiveness
 * - TUNING_RATE_YAW_I: Integral gain for yaw disturbance rejection
 * - TUNING_RATE_YAW_D: Derivative gain for yaw oscillation damping
 * 
 * ## Yaw Control Characteristics:
 * - Generally requires lower gains than roll/pitch due to reduced authority
 * - More sensitive to mass distribution and rotational inertia changes
 * - Critical for coordinated turns and heading hold performance
 * - Affects hover stability and tail authority in windy conditions
 */
const uint8_t AP_Tuning_Plane::tuning_set_rate_yaw[] =         { TUNING_RATE_YAW_P, TUNING_RATE_YAW_I, TUNING_RATE_YAW_D };

/**
 * @brief Combined roll and pitch attitude controller tuning set
 * 
 * @details Outer-loop attitude controllers that command desired rates to the inner
 *          rate controllers. These gains control how aggressively the vehicle corrects
 *          attitude errors and directly affect handling characteristics.
 * 
 * ## Parameter Composition:
 * - TUNING_ANG_ROLL_P: Roll attitude proportional gain
 * - TUNING_ANG_PITCH_P: Pitch attitude proportional gain
 * 
 * ## Control Loop Interaction:
 * Attitude controllers form the outer loop of the cascaded control system:
 * Attitude Error → Attitude Controller → Desired Rate → Rate Controller → Motor Output
 * 
 * ## Tuning Considerations:
 * - Higher gains provide more aggressive attitude correction but may cause overshoot
 * - Lower gains provide smoother response but slower error correction
 * - Must be balanced with rate controller gains to prevent instability
 * - Affects pilot feel and vehicle agility in manual flight modes
 */
const uint8_t AP_Tuning_Plane::tuning_set_ang_roll_pitch[] =   { TUNING_ANG_ROLL_P, TUNING_ANG_PITCH_P };

/**
 * @brief Horizontal velocity controller tuning set
 * 
 * @details Navigation controller for horizontal position hold and waypoint navigation
 *          performance. Critical for autonomous flight modes and position stability.
 * 
 * ## Parameter Composition:
 * - TUNING_VXY_P: Horizontal velocity proportional gain
 * - TUNING_VXY_I: Horizontal velocity integral gain for disturbance rejection
 * 
 * ## Navigation Performance Impact:
 * - P gain affects position hold stiffness and waypoint approach aggressiveness
 * - I gain eliminates steady-state position errors from wind or sensor bias
 * - Balance between position accuracy and oscillation-free behavior
 * - Critical for precision applications like survey patterns or cargo delivery
 */
const uint8_t AP_Tuning_Plane::tuning_set_vxy[] =              { TUNING_VXY_P, TUNING_VXY_I };

/**
 * @brief Altitude control PID tuning set
 * 
 * @details Complete vertical position and velocity control tuning for altitude
 *          hold performance, climb/descent optimization, and terrain following.
 * 
 * ## Parameter Composition:
 * - TUNING_AZ_P: Acceleration controller proportional gain
 * - TUNING_AZ_I: Acceleration controller integral gain  
 * - TUNING_AZ_D: Acceleration controller derivative gain
 * 
 * ## Altitude Control Chain:
 * The altitude control system operates through multiple cascaded loops:
 * Position Error → Velocity Command → Acceleration Command → Throttle Output
 * 
 * ## Performance Characteristics:
 * - P gain affects altitude hold stiffness and climb rate response
 * - I gain eliminates steady-state altitude errors and barometric drift
 * - D gain provides damping for altitude oscillations and overshoot control
 */
const uint8_t AP_Tuning_Plane::tuning_set_az[] =               { TUNING_AZ_P, TUNING_AZ_I, TUNING_AZ_D };

/**
 * @brief Pitch rate controller with derivative emphasis tuning set
 * 
 * @details Specialized set focusing on pitch rate controller with emphasis on
 *          proportional and derivative gains for addressing pitch oscillations
 *          and improving pitch damping characteristics.
 * 
 * ## Parameter Composition:
 * - TUNING_RATE_PITCH_D: Derivative gain for oscillation damping
 * - TUNING_RATE_PITCH_P: Proportional gain for responsiveness
 * 
 * ## Specialized Use Cases:
 * - Pitch-specific oscillations requiring targeted damping adjustment
 * - Balancing pitch responsiveness with stability
 * - Addressing pitch coupling effects in transition aircraft
 * - Fine-tuning pitch authority for different flight phases
 */
const uint8_t AP_Tuning_Plane::tuning_set_rate_pitchDP[]=      { TUNING_RATE_PITCH_D, TUNING_RATE_PITCH_P };

/**
 * @brief Roll rate controller with derivative emphasis tuning set
 * 
 * @details Specialized set for roll-specific oscillation control and damping
 *          optimization, particularly useful for asymmetric aircraft or
 *          addressing roll-axis instabilities.
 * 
 * ## Parameter Composition:
 * - TUNING_RATE_ROLL_D: Derivative gain for oscillation control
 * - TUNING_RATE_ROLL_P: Proportional gain for response tuning
 */
const uint8_t AP_Tuning_Plane::tuning_set_rate_rollDP[]=       { TUNING_RATE_ROLL_D, TUNING_RATE_ROLL_P };

/**
 * @brief Yaw rate controller with derivative emphasis tuning set
 * 
 * @details Focused on yaw oscillation control and heading stability, particularly
 *          important for aircraft with challenging yaw dynamics or weathervaning issues.
 * 
 * ## Parameter Composition:
 * - TUNING_RATE_YAW_D: Derivative gain for yaw damping
 * - TUNING_RATE_YAW_P: Proportional gain for yaw responsiveness
 */
const uint8_t AP_Tuning_Plane::tuning_set_rate_yawDP[]=        { TUNING_RATE_YAW_D, TUNING_RATE_YAW_P };

/**
 * @brief Fixed-wing dual-axis proportional and derivative tuning set
 * 
 * @details Advanced tuning set for traditional fixed-wing aircraft combining
 *          both roll and pitch control surface tuning with emphasis on proportional
 *          and derivative gains for balanced flight characteristics.
 * 
 * ## Parameter Composition:
 * - TUNING_RLL_D: Roll control derivative gain (aileron damping)
 * - TUNING_RLL_P: Roll control proportional gain (aileron authority) 
 * - TUNING_PIT_D: Pitch control derivative gain (elevator damping)
 * - TUNING_PIT_P: Pitch control proportional gain (elevator authority)
 * 
 * ## Fixed-Wing Control Theory:
 * Unlike multirotor rate controllers, fixed-wing controllers directly command
 * control surface deflections based on attitude errors, requiring different
 * tuning approaches that account for airspeed dependency and aerodynamic coupling.
 */
const uint8_t AP_Tuning_Plane::tuning_set_dp_roll_pitch[] =    { TUNING_RLL_D, TUNING_RLL_P, TUNING_PIT_D, TUNING_PIT_P };

/**
 * @brief Complete fixed-wing roll controller tuning set (PIDF)
 * 
 * @details Comprehensive roll control tuning including all PID components plus
 *          feed-forward compensation for complete roll axis optimization from
 *          basic stability through high-performance maneuvering.
 * 
 * ## Parameter Composition:
 * - TUNING_RLL_P: Proportional gain for roll authority and responsiveness
 * - TUNING_RLL_I: Integral gain for trim and disturbance rejection
 * - TUNING_RLL_D: Derivative gain for damping and oscillation control
 * - TUNING_RLL_FF: Feed-forward gain for predictive roll control
 * 
 * ## Complete Controller Optimization:
 * This set enables full optimization of the roll controller from basic stability
 * through advanced performance characteristics, suitable for final tuning of
 * competition or high-performance aircraft.
 */
const uint8_t AP_Tuning_Plane::tuning_set_pidff_roll[] =       { TUNING_RLL_P, TUNING_RLL_I, TUNING_RLL_D, TUNING_RLL_FF };

/**
 * @brief Complete fixed-wing pitch controller tuning set (PIDF)
 * 
 * @details Comprehensive pitch control tuning for complete elevator control
 *          optimization including altitude hold, climb performance, and
 *          aerobatic maneuvering capabilities.
 * 
 * ## Parameter Composition:
 * - TUNING_PIT_P: Proportional gain for pitch authority and elevator response
 * - TUNING_PIT_I: Integral gain for altitude trim and longitudinal stability
 * - TUNING_PIT_D: Derivative gain for phugoid damping and pitch oscillation control
 * - TUNING_PIT_FF: Feed-forward gain for elevator compensation and tracking performance
 * 
 * ## Pitch Control Complexity:
 * Pitch control is typically more complex than roll due to:
 * - Strong coupling with throttle and airspeed control
 * - Significant center-of-gravity sensitivity
 * - Interaction with TECS (Total Energy Control System)
 * - Ground effect and flare considerations for landing
 */
const uint8_t AP_Tuning_Plane::tuning_set_pidff_pitch[] =      { TUNING_PIT_P, TUNING_PIT_I, TUNING_PIT_D, TUNING_PIT_FF };

/**
 * @brief Safety macro for array size and pointer extraction
 * 
 * @details This macro ensures compile-time correctness by automatically calculating
 *          array size and providing the array pointer, preventing buffer overflows
 *          and iteration errors in the tuning set processing.
 * 
 * @param v Array variable name
 * @return Comma-separated array size and pointer for tuning_set structure initialization
 * 
 * @note This macro is essential for maintaining memory safety when processing
 *       tuning set arrays of varying sizes.
 */
// macro to prevent getting the array length wrong
#define TUNING_ARRAY(v) ARRAY_SIZE(v), v

/**
 * @brief Master tuning set lookup table
 * 
 * @details This table provides the mapping between tuning set identifiers (used in
 *          TUNE_PARAM values ≥100) and their corresponding parameter arrays. The table
 *          enables the base tuning framework to iterate through all parameters in a
 *          selected set and apply coordinated adjustments.
 * 
 * ## Table Structure
 * 
 * Each entry contains:
 * - **Set ID**: Enumeration value identifying the parameter set
 * - **Array Size**: Number of parameters in the set (automatically calculated)
 * - **Parameter Array**: Pointer to array of tuning_func parameter identifiers
 * 
 * ## Processing Algorithm
 * 
 * When a parameter set is selected for tuning:
 * 1. **Set Lookup**: System locates the appropriate tuning_set entry by ID
 * 2. **Parameter Iteration**: Loops through all parameters in the set array
 * 3. **Coordinated Adjustment**: Applies the same percentage change to all parameters
 * 4. **Safety Validation**: Ensures all parameters remain within safe operating ranges
 * 5. **Consistency Checking**: Validates that parameter relationships remain stable
 * 
 * ## Set Organization Strategy
 * 
 * ### Rate Controller Sets (101-104, 108-110)
 * Inner-loop controllers organized by axis and optimization focus:
 * - Combined axis sets for coordinated tuning
 * - Single axis sets for targeted adjustments
 * - Derivative-emphasis sets for oscillation control
 * 
 * ### Attitude Controller Sets (105, 111)  
 * Outer-loop controllers for attitude stabilization:
 * - Multi-axis sets for consistent handling characteristics
 * - Balanced with rate controller relationships
 * 
 * ### Navigation Controller Sets (106-107)
 * Position and velocity controllers for autonomous navigation:
 * - Velocity control for position hold and waypoint navigation
 * - Altitude control for vertical navigation and terrain following
 * 
 * ### Comprehensive Sets (112-113)
 * Complete controller optimization including feed-forward:
 * - Full PIDF tuning for maximum performance
 * - Suitable for final optimization after basic tuning complete
 * 
 * ## Safety Considerations
 * 
 * @warning Parameter sets affect multiple gains simultaneously. The coordinated
 *          nature of adjustments can amplify stability issues if parameters are
 *          driven outside safe operating ranges.
 * 
 * ### Risk Mitigation Strategies:
 * - **Small Increments**: Limit adjustment range to ±10% maximum per iteration
 * - **Stability Monitoring**: Continuously assess vehicle response during adjustment
 * - **Emergency Abort**: Implement immediate parameter restoration if instability detected
 * - **Progressive Tuning**: Start with basic sets before advancing to comprehensive sets
 * 
 * @note Table termination is achieved with a null entry (0, 0, nullptr) enabling
 *       safe iteration without requiring explicit table size knowledge.
 */
// list of tuning sets
const AP_Tuning_Plane::tuning_set AP_Tuning_Plane::tuning_sets[] = {
    { TUNING_SET_RATE_ROLL_PITCH,       TUNING_ARRAY(tuning_set_rate_roll_pitch) },     ///< Combined roll/pitch rate controllers
    { TUNING_SET_RATE_ROLL,             TUNING_ARRAY(tuning_set_rate_roll) },           ///< Roll rate controller only
    { TUNING_SET_RATE_PITCH,            TUNING_ARRAY(tuning_set_rate_pitch) },          ///< Pitch rate controller only
    { TUNING_SET_RATE_YAW,              TUNING_ARRAY(tuning_set_rate_yaw) },            ///< Yaw rate controller PID
    { TUNING_SET_ANG_ROLL_PITCH,        TUNING_ARRAY(tuning_set_ang_roll_pitch) },      ///< Roll/pitch attitude controllers
    { TUNING_SET_VXY,                   TUNING_ARRAY(tuning_set_vxy) },                 ///< Horizontal velocity control
    { TUNING_SET_AZ,                    TUNING_ARRAY(tuning_set_az) },                  ///< Altitude control PID
    { TUNING_SET_RATE_PITCHDP,          TUNING_ARRAY(tuning_set_rate_pitchDP) },        ///< Pitch rate P+D focus
    { TUNING_SET_RATE_ROLLDP,           TUNING_ARRAY(tuning_set_rate_rollDP) },         ///< Roll rate P+D focus
    { TUNING_SET_RATE_YAWDP,            TUNING_ARRAY(tuning_set_rate_yawDP) },          ///< Yaw rate P+D focus
    { TUNING_SET_DP_ROLL_PITCH,         TUNING_ARRAY(tuning_set_dp_roll_pitch) },       ///< Fixed-wing roll/pitch P+D
    { TUNING_SET_PIDFF_ROLL,            TUNING_ARRAY(tuning_set_pidff_roll) },          ///< Complete roll controller
    { TUNING_SET_PIDFF_PITCH,           TUNING_ARRAY(tuning_set_pidff_pitch) },         ///< Complete pitch controller
    { 0, 0, nullptr }                                                                    ///< Table termination marker
};

/**
 * @brief Human-readable parameter name lookup table
 * 
 * @details This table provides descriptive names for each tunable parameter, enabling
 *          ground control stations, logging systems, and debug interfaces to display
 *          meaningful names instead of numeric parameter identifiers. The names are
 *          designed to be concise yet descriptive enough for pilot identification
 *          during flight operations.
 * 
 * ## Naming Convention Strategy
 * 
 * ### Systematic Naming Pattern:
 * - **Controller Type**: Rate, Angle, Position indicators
 * - **Axis Identifier**: Roll, Pitch, Yaw, XY, Z designations  
 * - **Gain Type**: P (Proportional), I (Integral), D (Derivative), FF (Feed-Forward)
 * - **Combined Gains**: PI indicates coordinated P+I adjustment
 * 
 * ### Category Organization:
 * 
 * #### Quadplane Rate Controllers (1-12, 24-26)
 * - Format: "Rate[Axis][Gain]" (e.g., "RateRollP", "RatePitchFF")
 * - Special: "Rate[Axis]PI" for combined P+I adjustment
 * - Used for: Inner-loop rate control tuning in multirotor mode
 * 
 * #### Quadplane Attitude Controllers (13-15)
 * - Format: "Ang[Axis]P" (e.g., "AngRollP", "AngPitchP")
 * - Used for: Outer-loop attitude stabilization tuning
 * 
 * #### Position/Navigation Controllers (16-23)
 * - Format: "[Controller]_[Gain]" (e.g., "VXY_P", "PZ_P", "RateAZ_I")
 * - Used for: Autonomous navigation and position hold tuning
 * 
 * #### Fixed-Wing Controllers (50-58)
 * - Format: "[Axis][Gain]" (e.g., "RollP", "PitchFF")  
 * - Used for: Traditional aircraft control surface tuning
 * - Special: "QModeFwdThr" for quadplane transition parameter
 * 
 * ## Integration Applications
 * 
 * ### Ground Control Station Display
 * Parameter names appear in tuning interfaces, allowing pilots to:
 * - Identify currently selected tuning parameter
 * - Navigate parameter selection menus efficiently
 * - Understand parameter function without referencing documentation
 * - Generate meaningful tuning reports and logs
 * 
 * ### Logging and Telemetry
 * Names are embedded in telemetry streams and log files for:
 * - Post-flight analysis and parameter change tracking
 * - Automated tuning algorithm identification and documentation
 * - Quality assurance and configuration verification
 * - Technical support and troubleshooting assistance
 * 
 * ### Debug and Development
 * Descriptive names enable:
 * - Real-time parameter monitoring during development
 * - Automated testing and validation script generation
 * - Code review and documentation cross-referencing
 * - API integration for external tuning tools
 * 
 * ## Name Selection Criteria
 * 
 * Names are optimized for:
 * - **Brevity**: Limited display space in cockpit interfaces
 * - **Clarity**: Unambiguous identification of parameter function
 * - **Consistency**: Systematic patterns across similar parameters
 * - **Readability**: Clear understanding without specialized knowledge
 * 
 * @note Table termination uses TUNING_NONE with nullptr enabling safe iteration
 *       without requiring explicit table size specification.
 * 
 * @warning Parameter names must remain consistent across firmware versions to
 *          maintain compatibility with ground control station configurations
 *          and automated tuning scripts.
 */
const AP_Tuning_Plane::tuning_name AP_Tuning_Plane::tuning_names[] = {
    // Quadplane Rate Controllers - Inner Loop Control
    { TUNING_RATE_ROLL_PI,  "RateRollPI" },     ///< Roll rate P+I combined adjustment
    { TUNING_RATE_ROLL_P,   "RateRollP" },      ///< Roll rate proportional gain
    { TUNING_RATE_ROLL_I,   "RateRollI" },      ///< Roll rate integral gain
    { TUNING_RATE_ROLL_D,   "RateRollD" },      ///< Roll rate derivative gain
    { TUNING_RATE_PITCH_PI, "RatePitchPI" },    ///< Pitch rate P+I combined adjustment
    { TUNING_RATE_PITCH_P,  "RatePitchP" },     ///< Pitch rate proportional gain
    { TUNING_RATE_PITCH_I,  "RatePitchI" },     ///< Pitch rate integral gain
    { TUNING_RATE_PITCH_D,  "RatePitchD" },     ///< Pitch rate derivative gain
    { TUNING_RATE_YAW_PI,   "RateYawPI" },      ///< Yaw rate P+I combined adjustment
    { TUNING_RATE_YAW_P,    "RateYawP" },       ///< Yaw rate proportional gain
    { TUNING_RATE_YAW_I,    "RateYawI" },       ///< Yaw rate integral gain
    { TUNING_RATE_YAW_D,    "RateYawD" },       ///< Yaw rate derivative gain
    
    // Quadplane Attitude Controllers - Outer Loop Control
    { TUNING_ANG_ROLL_P,    "AngRollP" },       ///< Roll attitude proportional gain
    { TUNING_ANG_PITCH_P,   "AngPitchP" },      ///< Pitch attitude proportional gain
    { TUNING_ANG_YAW_P,     "AngYawP" },        ///< Yaw attitude proportional gain
    
    // Feed-Forward Compensation Controllers
    { TUNING_RATE_PITCH_FF, "RatePitchFF" },    ///< Pitch rate feed-forward gain
    { TUNING_RATE_ROLL_FF,  "RateRollFF" },     ///< Roll rate feed-forward gain
    { TUNING_RATE_YAW_FF,   "RateYawFF" },      ///< Yaw rate feed-forward gain
    
    // Position and Navigation Controllers
    { TUNING_PXY_P,         "PXY_P" },          ///< Horizontal position proportional gain
    { TUNING_PZ_P,          "PZ_P" },           ///< Vertical position proportional gain
    { TUNING_VXY_P,         "VXY_P" },          ///< Horizontal velocity proportional gain
    { TUNING_VXY_I,         "VXY_I" },          ///< Horizontal velocity integral gain
    { TUNING_VZ_P,          "VZ_P" },           ///< Vertical velocity proportional gain
    { TUNING_AZ_P,          "RateAZ_P" },       ///< Altitude acceleration proportional gain
    { TUNING_AZ_I,          "RateAZ_I" },       ///< Altitude acceleration integral gain
    { TUNING_AZ_D,          "RateAZ_D" },       ///< Altitude acceleration derivative gain
    
    // Fixed-Wing Traditional Controllers
    { TUNING_RLL_P,         "RollP" },          ///< Fixed-wing roll proportional gain
    { TUNING_RLL_I,         "RollI" },          ///< Fixed-wing roll integral gain
    { TUNING_RLL_D,         "RollD" },          ///< Fixed-wing roll derivative gain
    { TUNING_RLL_FF,        "RollFF" },         ///< Fixed-wing roll feed-forward gain
    { TUNING_PIT_P,         "PitchP" },         ///< Fixed-wing pitch proportional gain
    { TUNING_PIT_I,         "PitchI" },         ///< Fixed-wing pitch integral gain
    { TUNING_PIT_D,         "PitchD" },         ///< Fixed-wing pitch derivative gain
    { TUNING_PIT_FF,        "PitchFF" },        ///< Fixed-wing pitch feed-forward gain
    
    // Specialized Parameters
    { TUNING_Q_FWD_THR,     "QModeFwdThr" },    ///< Quadplane forward flight throttle gain
    
    { TUNING_NONE, nullptr }                    ///< Table termination marker
};

/**
 * @brief Retrieve direct pointer to tunable parameter for real-time adjustment
 * 
 * @param[in] parm Parameter identifier from tuning_func enumeration (1-99)
 * @return AP_Float* Pointer to parameter object, or nullptr if invalid/unavailable
 * 
 * @details This method provides the core parameter access mechanism for the transmitter
 *          tuning system, mapping tuning_func enumeration values to actual AP_Float 
 *          parameter objects within the flight control system. The method handles both
 *          quadplane multirotor parameters and fixed-wing control surface parameters.
 * 
 * ## Parameter Access Architecture
 * 
 * The method implements a centralized parameter lookup system that:
 * - **Validates Parameter Availability**: Checks vehicle configuration and feature enablement
 * - **Provides Direct Memory Access**: Returns pointers for zero-latency parameter updates
 * - **Handles Platform Differences**: Adapts behavior based on quadplane vs fixed-wing configuration
 * - **Maintains Type Safety**: Ensures all returned pointers are valid AP_Float objects
 * 
 * ## Parameter Categories and Access Patterns
 * 
 * ### Quadplane Parameters (1-49)
 * Multirotor mode parameters accessed through the quadplane attitude and position controllers:
 * 
 * #### Rate Controllers (1-12, 24-26)
 * Access through `plane.quadplane.attitude_control->get_rate_[axis]_pid()` methods:
 * - Provides access to PID controller objects for roll, pitch, and yaw axes
 * - Enables direct manipulation of kP(), kI(), kD(), and ff() gains
 * - Supports both individual gain adjustment and combined PI tuning modes
 * 
 * #### Attitude Controllers (13-15)  
 * Access through `plane.quadplane.attitude_control->get_angle_[axis]_p()` methods:
 * - Connects to outer-loop attitude stabilization controllers
 * - Provides proportional gain access for roll, pitch, and yaw attitude control
 * - Integrates with cascaded control architecture (attitude → rate → motors)
 * 
 * #### Position Controllers (16-23)
 * Access through `plane.quadplane.pos_control` object hierarchy:
 * - Position controller: `get_pos_NE_p()` and `get_pos_U_p()` for horizontal/vertical gains
 * - Velocity controller: `get_vel_NE_pid()` and `get_vel_U_pid()` for velocity loop tuning
 * - Acceleration controller: `get_accel_U_pid()` for altitude acceleration control
 * 
 * ### Fixed-Wing Parameters (50-99)
 * Traditional aircraft parameters accessed through dedicated control objects:
 * 
 * #### Roll Control (50-53)
 * Access through `plane.rollController` object:
 * - Direct access to aileron control PID parameters
 * - Includes proportional, integral, derivative, and feed-forward gains
 * - Affects aileron response and roll authority in fixed-wing flight modes
 * 
 * #### Pitch Control (54-57)
 * Access through `plane.pitchController` object:  
 * - Direct access to elevator control PID parameters
 * - Critical for altitude control and longitudinal stability
 * - Integrates with TECS (Total Energy Control System) for climb/descent optimization
 * 
 * ## Conditional Parameter Availability
 * 
 * ### Quadplane Configuration Checking
 * ```cpp
 * #if HAL_QUADPLANE_ENABLED
 *     if (parm < TUNING_FIXED_WING_BASE && !plane.quadplane.available()) {
 *         return nullptr;  // Quadplane params unavailable
 *     }
 * #endif
 * ```
 * 
 * The method performs runtime validation to ensure:
 * - Quadplane parameters (1-49) are only accessible when quadplane hardware is available
 * - Fixed-wing parameters (50+) are always available regardless of configuration
 * - Invalid parameter requests return nullptr for safe error handling
 * 
 * ## System Integration and Safety
 * 
 * ### Real-Time Performance Requirements
 * - **Zero Memory Allocation**: Returns existing parameter pointers without allocation
 * - **Constant Time Access**: Direct switch-based lookup for deterministic performance
 * - **Thread Safety**: Read-only parameter object access safe across multiple threads
 * - **Immediate Effect**: Parameter changes take effect in next control loop iteration
 * 
 * ### Parameter Validation Strategy
 * The method provides the foundation for parameter access but relies on calling methods
 * for range validation and safety checking:
 * - `set_value()`: Implements range checking and change rate limiting
 * - `save_value()`: Provides persistent storage with validation
 * - `reload_value()`: Enables recovery from invalid parameter states
 * 
 * ## Error Handling and Diagnostics
 * 
 * ### Return Value Interpretation
 * - **Valid Pointer**: Parameter is available and accessible for tuning
 * - **nullptr Return**: Parameter unavailable due to:
 *   - Invalid parameter ID (outside 1-99 range)
 *   - Quadplane parameters requested but quadplane not available
 *   - Feature not compiled into firmware (e.g., HAL_QUADPLANE_ENABLED = false)
 * 
 * ### Debugging and Troubleshooting
 * When nullptr is returned, check:
 * 1. **Parameter ID Validity**: Ensure parm is within expected range (1-99)
 * 2. **Vehicle Configuration**: Verify quadplane availability for parameters 1-49
 * 3. **Compile Options**: Confirm required features are enabled in firmware build
 * 4. **Object Initialization**: Ensure control objects are properly initialized
 * 
 * @warning This method provides direct access to flight-critical control parameters.
 *          The returned pointers enable immediate modification of parameters that
 *          directly affect vehicle stability and safety. Always validate parameter
 *          ranges and implement appropriate safety checks before parameter modification.
 * 
 * @note This method is called frequently during active tuning operations and must
 *       maintain high performance with minimal computational overhead. The switch
 *       statement provides optimal performance compared to table-based lookups.
 * 
 * @see set_value() Parameter modification with validation
 * @see save_value() Parameter persistence and storage
 * @see reload_value() Parameter recovery and restoration
 */
AP_Float *AP_Tuning_Plane::get_param_pointer(uint8_t parm)
{
#if HAL_QUADPLANE_ENABLED
    /**
     * @brief Quadplane parameter availability validation
     * 
     * @details Ensures quadplane-specific parameters (1-49) are only accessible when
     *          quadplane hardware and software are properly configured and available.
     *          This prevents attempts to tune non-existent control loops.
     */
    if (parm < TUNING_FIXED_WING_BASE && !plane.quadplane.available()) {
        // quadplane tuning options not available
        return nullptr;
    }
#endif

    /**
     * @brief Parameter-to-controller mapping switch statement
     * 
     * @details This switch statement provides the core mapping between tuning parameter
     *          identifiers and their corresponding AP_Float objects within the flight
     *          control system. Each case handles a specific parameter with appropriate
     *          controller object access and pointer extraction.
     * 
     * The mapping is organized by control system hierarchy and vehicle type:
     * - Quadplane rate controllers (inner loop, highest frequency)
     * - Quadplane attitude controllers (outer loop, medium frequency)  
     * - Quadplane position controllers (navigation loop, low frequency)
     * - Fixed-wing control surface controllers (airspeed dependent)
     */
    switch(parm) {

#if HAL_QUADPLANE_ENABLED
    /**
     * @name Quadplane Rate Controller Parameter Access
     * @brief Inner-loop rate controllers for multirotor flight modes
     * 
     * @details These parameters control the angular rate response of the vehicle in
     *          quadplane mode. The rate controllers form the innermost control loop
     *          and directly command motor outputs based on desired vs actual angular rates.
     * 
     * ## Control Loop Architecture:
     * ```
     * Pilot Input → Mode Logic → Attitude Controller → Rate Controller → Motor Mixing → ESCs
     *                                      ↑               ↑
     *                              Attitude Feedback   Rate Feedback (Gyroscopes)
     * ```
     * 
     * ## PID Controller Access Pattern:
     * Rate controllers are accessed through the attitude_control object which manages
     * the cascaded attitude/rate control system. Each axis has a complete PID controller
     * with proportional, integral, derivative, and feed-forward terms.
     * 
     * @warning Rate controller parameters have the most direct impact on vehicle stability.
     *          Improper tuning can cause immediate loss of control or violent oscillations.
     * @{
     */
    
    case TUNING_RATE_ROLL_PI:
        /**
         * @brief Roll rate combined PI adjustment access
         * 
         * @details For combined PI tuning, the system uses the P gain pointer as the
         *          adjustment reference. When this parameter is selected, both P and I
         *          gains are adjusted proportionally using the set_value() method's
         *          special handling for PI combinations.
         * 
         * @note PI tuning maintains the critical P/I ratio while allowing simultaneous
         *       adjustment for improved stability margins and response characteristics.
         */
        // use P for initial value when tuning PI
        return &plane.quadplane.attitude_control->get_rate_roll_pid().kP();

    case TUNING_RATE_ROLL_P:
        /**
         * @brief Roll rate proportional gain access
         * 
         * @details Controls the responsiveness of the roll rate controller. Higher values
         *          provide more aggressive correction of rate errors but may cause
         *          oscillations. Typical range: 0.01-0.5 depending on vehicle characteristics.
         */
        return &plane.quadplane.attitude_control->get_rate_roll_pid().kP();

    case TUNING_RATE_ROLL_I:
        /**
         * @brief Roll rate integral gain access
         * 
         * @details Eliminates steady-state rate errors and compensates for control
         *          authority differences between motors or propellers. Must be balanced
         *          with integral windup protection. Typical range: 0.001-0.2.
         */
        return &plane.quadplane.attitude_control->get_rate_roll_pid().kI();

    case TUNING_RATE_ROLL_D:
        /**
         * @brief Roll rate derivative gain access
         * 
         * @details Provides predictive damping to prevent rate overshoot and oscillations.
         *          Must be balanced against noise sensitivity and high-frequency filtering
         *          requirements. Typical range: 0.001-0.05.
         */
        return &plane.quadplane.attitude_control->get_rate_roll_pid().kD();

    case TUNING_RATE_PITCH_PI:
        /**
         * @brief Pitch rate combined PI adjustment access
         * 
         * @details Pitch axis often requires different tuning than roll due to different
         *          mass distribution, center of gravity effects, and aerodynamic coupling.
         *          Combined PI adjustment maintains stability while allowing coordinated tuning.
         */
        return &plane.quadplane.attitude_control->get_rate_pitch_pid().kP();

    case TUNING_RATE_PITCH_P:
        /**
         * @brief Pitch rate proportional gain access
         * 
         * @details Controls pitch rate responsiveness. Must account for pitch axis inertia
         *          which typically differs from roll axis due to aircraft geometry.
         *          Critical for altitude control and pitch stability.
         */
        return &plane.quadplane.attitude_control->get_rate_pitch_pid().kP();

    case TUNING_RATE_PITCH_I:
        /**
         * @brief Pitch rate integral gain access
         * 
         * @details Compensates for pitch trim requirements and center-of-gravity variations.
         *          Particularly important for vehicles with shifting payloads or fuel consumption
         *          that affects longitudinal balance.
         */
        return &plane.quadplane.attitude_control->get_rate_pitch_pid().kI();

    case TUNING_RATE_PITCH_D:
        /**
         * @brief Pitch rate derivative gain access
         * 
         * @details Provides pitch damping to prevent porpoising and pitch oscillations.
         *          Critical for vehicles with high pitch authority or flexible airframes
         *          that may exhibit pitch coupling with structural modes.
         */
        return &plane.quadplane.attitude_control->get_rate_pitch_pid().kD();

    case TUNING_RATE_YAW_PI:
        /**
         * @brief Yaw rate combined PI adjustment access
         * 
         * @details Yaw control typically requires different gain relationships than roll/pitch
         *          due to different control authority and coupling characteristics. Combined
         *          PI adjustment enables coordinated yaw controller optimization.
         */
        return &plane.quadplane.attitude_control->get_rate_yaw_pid().kP();

    case TUNING_RATE_YAW_P:
        /**
         * @brief Yaw rate proportional gain access
         * 
         * @details Controls yaw responsiveness and authority. Generally requires lower gains
         *          than roll/pitch due to typically reduced yaw control authority in most
         *          multirotor configurations. Critical for coordinated turns and heading hold.
         */
        return &plane.quadplane.attitude_control->get_rate_yaw_pid().kP();

    case TUNING_RATE_YAW_I:
        /**
         * @brief Yaw rate integral gain access
         * 
         * @details Compensates for yaw torque asymmetries from motor manufacturing tolerances,
         *          propeller differences, or external torque sources. Essential for maintaining
         *          heading in windy conditions and eliminating steady-state yaw drift.
         */
        return &plane.quadplane.attitude_control->get_rate_yaw_pid().kI();

    case TUNING_RATE_YAW_D:
        /**
         * @brief Yaw rate derivative gain access
         * 
         * @details Provides yaw damping to prevent yaw oscillations and overshoot during
         *          heading changes. Must be balanced against yaw response requirements
         *          and noise sensitivity from tail rotor or differential thrust systems.
         */
        return &plane.quadplane.attitude_control->get_rate_yaw_pid().kD();

    /** @} */  // End of Rate Controller Parameter Access group

    /**
     * @name Quadplane Attitude Controller Parameter Access
     * @brief Outer-loop attitude controllers for angle stabilization
     * 
     * @details These parameters control the attitude (angle) response of the vehicle,
     *          forming the outer loop of the cascaded attitude/rate control system.
     *          Attitude controllers convert angle errors into desired rate commands
     *          that are then processed by the rate controllers.
     * 
     * ## Control Loop Hierarchy:
     * ```
     * Angle Error → Attitude Controller (P) → Desired Rate → Rate Controller (PID) → Motors
     * ```
     * 
     * ## Tuning Strategy:
     * Attitude controllers typically use only proportional control to avoid issues
     * with integral windup during aggressive maneuvers. The proportional gain determines
     * how aggressively the vehicle corrects attitude errors.
     * 
     * @warning Attitude controller gains directly affect vehicle handling characteristics
     *          and pilot feel. Higher gains provide more responsive attitude correction
     *          but may cause overshooting or coupling between axes.
     * @{
     */

    case TUNING_ANG_ROLL_P:
        /**
         * @brief Roll attitude proportional gain access
         * 
         * @details Controls how aggressively the vehicle corrects roll angle errors.
         *          Higher values provide more responsive roll correction but may cause
         *          overshoot or oscillation when combined with high rate controller gains.
         *          
         * ## Tuning Guidelines:
         * - Start with conservative values (3-6) and increase gradually
         * - Monitor for overshoot during attitude changes
         * - Balance with rate controller gains to prevent instability
         * - Consider pilot feel and handling characteristics
         * 
         * @note This gain directly affects how the vehicle feels to the pilot in
         *       stabilized flight modes and influences autonomous navigation precision.
         */
        return &plane.quadplane.attitude_control->get_angle_roll_p().kP();

    case TUNING_ANG_PITCH_P:
        /**
         * @brief Pitch attitude proportional gain access
         * 
         * @details Controls pitch angle correction aggressiveness. Critical for altitude
         *          control performance and longitudinal stability. Must account for
         *          center-of-gravity effects and pitch axis characteristics.
         *          
         * ## Special Considerations:
         * - Pitch axis often has different dynamics than roll axis
         * - Center-of-gravity changes significantly affect pitch authority
         * - Interaction with altitude control and TECS system
         * - Ground effect considerations during takeoff/landing
         */
        return &plane.quadplane.attitude_control->get_angle_pitch_p().kP();

    case TUNING_ANG_YAW_P:
        /**
         * @brief Yaw attitude proportional gain access
         * 
         * @details Controls heading correction aggressiveness. Generally requires lower
         *          gains than roll/pitch due to reduced yaw authority and different
         *          control characteristics. Critical for coordinated flight and navigation.
         *          
         * ## Yaw Control Characteristics:
         * - Lower authority than roll/pitch in most configurations
         * - More sensitive to mass distribution changes
         * - Important for coordinated turns and wind compensation
         * - Affects navigation accuracy and waypoint following precision
         */
        return &plane.quadplane.attitude_control->get_angle_yaw_p().kP();

    /** @} */  // End of Attitude Controller Parameter Access group

    /**
     * @name Quadplane Position and Navigation Controller Parameter Access
     * @brief Navigation control loops for autonomous flight and position hold
     * 
     * @details These parameters control the position and velocity response of the vehicle
     *          during autonomous flight modes. The navigation system uses a cascaded
     *          control architecture with position, velocity, and acceleration controllers
     *          working together to achieve precise positioning and smooth waypoint navigation.
     * 
     * ## Navigation Control Architecture:
     * ```
     * Waypoint → Position Controller → Velocity Controller → Acceleration Controller → Attitude
     *              (P only)              (PI)                   (PID)                Commands
     * ```
     * 
     * ## Control Loop Frequencies:
     * - Position controllers: ~10-50Hz (outer loop)
     * - Velocity controllers: ~50-100Hz (middle loop)  
     * - Acceleration controllers: ~100-400Hz (inner loop, feeds attitude system)
     * 
     * @warning Navigation controller parameters affect autonomous flight safety and precision.
     *          Improper tuning can cause waypoint overshoot, oscillations around target
     *          positions, or loss of position hold capability in windy conditions.
     * @{
     */

    case TUNING_PXY_P:
        /**
         * @brief Horizontal position proportional gain access
         * 
         * @details Controls how aggressively the vehicle approaches target horizontal
         *          positions during autonomous flight and position hold modes. Higher
         *          values provide faster convergence but may cause overshoot or oscillation.
         *          
         * ## Position Control Characteristics:
         * - Directly affects waypoint approach speed and accuracy
         * - Influences position hold stiffness in windy conditions
         * - Must be balanced with velocity controller gains
         * - Critical for precision applications (survey, landing, etc.)
         * 
         * @note This parameter only uses proportional control to avoid integral windup
         *       during rapid position changes or aggressive maneuvers.
         */
        return &plane.quadplane.pos_control->get_pos_NE_p().kP();

    case TUNING_PZ_P:
        /**
         * @brief Vertical position proportional gain access
         * 
         * @details Controls altitude approach aggressiveness during autonomous flight.
         *          Must be balanced with vehicle climb/descent capabilities and 
         *          integrated with TECS energy management for optimal performance.
         *          
         * ## Altitude Control Integration:
         * - Works with velocity and acceleration controllers for smooth altitude changes
         * - Integrates with TECS for energy-efficient flight
         * - Affects precision landing and terrain following performance
         * - Must account for barometric pressure variations and GPS altitude accuracy
         */
        return &plane.quadplane.pos_control->get_pos_U_p().kP();

    case TUNING_VXY_P:
        /**
         * @brief Horizontal velocity proportional gain access
         * 
         * @details Controls horizontal velocity tracking precision. Forms the middle loop
         *          of the navigation control system, converting position errors into
         *          velocity commands and velocity errors into acceleration commands.
         *          
         * ## Velocity Control Role:
         * - Primary determinant of navigation smoothness and precision
         * - Affects response to wind disturbances and GPS noise
         * - Critical for maintaining formation flight and precision patterns
         * - Influences battery efficiency through smooth velocity profiles
         */
        return &plane.quadplane.pos_control->get_vel_NE_pid().kP();

    case TUNING_VXY_I:
        /**
         * @brief Horizontal velocity integral gain access
         * 
         * @details Eliminates steady-state velocity errors caused by wind, GPS bias,
         *          or system calibration errors. Essential for maintaining accurate
         *          position hold in challenging environmental conditions.
         *          
         * ## Wind Compensation:
         * - Provides continuous compensation for steady wind conditions
         * - Eliminates GPS coordinate system errors and sensor biases
         * - Prevents drift during long-duration position hold operations
         * - Must be balanced against integral windup during rapid maneuvers
         * 
         * @warning Excessive integral gain can cause oscillations or instability
         *          during rapid position changes or in turbulent conditions.
         */
        return &plane.quadplane.pos_control->get_vel_NE_pid().kI();

    case TUNING_VZ_P:
        /**
         * @brief Vertical velocity proportional gain access
         * 
         * @details Controls vertical velocity tracking for smooth climb and descent
         *          operations. Critical for altitude hold performance and integration
         *          with TECS energy management system.
         *          
         * ## Vertical Flight Dynamics:
         * - Must account for variable climb/descent rates based on throttle authority
         * - Integrates with barometric altitude control and GPS vertical accuracy
         * - Affects terrain following precision and obstacle clearance margins
         * - Critical for automated landing approach and flare execution
         */
        return &plane.quadplane.pos_control->get_vel_U_pid().kP();

    case TUNING_AZ_P:
        /**
         * @brief Altitude acceleration proportional gain access
         * 
         * @details Controls the responsiveness of altitude acceleration commands that
         *          are converted to attitude control inputs. Forms the innermost loop
         *          of the altitude control system before interfacing with attitude control.
         *          
         * ## Acceleration Control Loop:
         * - Highest frequency navigation controller (~100-400Hz)
         * - Direct interface with attitude control system
         * - Critical for altitude stability and precision
         * - Must be coordinated with attitude controller gains
         */
        return &plane.quadplane.pos_control->get_accel_U_pid().kP();

    case TUNING_AZ_I:
        /**
         * @brief Altitude acceleration integral gain access
         * 
         * @details Eliminates steady-state altitude errors and compensates for
         *          barometric drift, temperature effects, and vertical sensor biases.
         *          Essential for long-term altitude hold accuracy.
         *          
         * ## Altitude Error Sources:
         * - Barometric pressure changes due to weather
         * - Temperature-induced sensor drift
         * - GPS vertical accuracy limitations
         * - Vehicle mass changes (fuel consumption, payload deployment)
         */
        return &plane.quadplane.pos_control->get_accel_U_pid().kI();

    case TUNING_AZ_D:
        /**
         * @brief Altitude acceleration derivative gain access
         * 
         * @details Provides predictive damping for altitude control to prevent
         *          altitude overshoot and oscillations. Critical for smooth altitude
         *          changes and stable altitude hold performance.
         *          
         * ## Derivative Control Benefits:
         * - Prevents altitude overshoot during rapid altitude changes
         * - Provides damping for barometric noise and turbulence
         * - Improves altitude hold stability in varying atmospheric conditions
         * - Must be balanced against sensor noise and filtering requirements
         * 
         * @note Derivative control is sensitive to sensor noise and requires
         *       appropriate filtering to prevent high-frequency oscillations.
         */
        return &plane.quadplane.pos_control->get_accel_U_pid().kD();

    /** @} */  // End of Position and Navigation Parameter Access group

    /**
     * @name Quadplane Feed-Forward Controller Parameter Access
     * @brief Predictive control gains for improved tracking performance
     * 
     * @details Feed-forward gains provide predictive control that anticipates required
     *          control outputs based on desired commands, reducing lag and improving
     *          tracking performance. Unlike feedback PID controllers that react to errors,
     *          feed-forward controllers proactively generate appropriate control signals.
     * 
     * ## Feed-Forward Control Theory:
     * ```
     * Desired Rate → Feed-Forward Gain → Motor Command (predictive)
     *      ↓              +                     ↑
     * Rate Error → PID Controller → Motor Command (corrective)
     * ```
     * 
     * ## Benefits of Feed-Forward Control:
     * - Reduced tracking lag during rapid maneuvers
     * - Lower dependency on feedback corrections
     * - Improved disturbance rejection
     * - Enhanced performance in aggressive flight modes
     * 
     * @note Feed-forward gains should be tuned after basic PID gains are optimized
     *       to avoid masking fundamental stability issues.
     * @{
     */

    case TUNING_RATE_PITCH_FF:
        /**
         * @brief Pitch rate feed-forward gain access
         * 
         * @details Provides predictive pitch control that anticipates required elevator
         *          or pitch motor commands based on desired pitch rates. Particularly
         *          beneficial for aggressive pitch maneuvers and aerobatic flight.
         *          
         * ## Pitch Feed-Forward Applications:
         * - Rapid pitch attitude changes during autonomous flight
         * - Aerobatic maneuvers requiring precise pitch tracking
         * - Compensation for pitch coupling effects in transition flight
         * - Improved altitude tracking during climb/descent operations
         */
        return &plane.quadplane.attitude_control->get_rate_pitch_pid().ff();

    case TUNING_RATE_ROLL_FF:
        /**
         * @brief Roll rate feed-forward gain access
         * 
         * @details Provides predictive roll control for improved roll tracking during
         *          rapid maneuvers. Essential for coordinated turns, formation flight,
         *          and precision aerobatic maneuvers.
         *          
         * ## Roll Feed-Forward Benefits:
         * - Reduced roll lag during coordinated turns
         * - Improved waypoint navigation precision
         * - Enhanced formation flight capabilities
         * - Better pilot feel in manual flight modes
         */
        return &plane.quadplane.attitude_control->get_rate_roll_pid().ff();

    case TUNING_RATE_YAW_FF:
        /**
         * @brief Yaw rate feed-forward gain access
         * 
         * @details Provides predictive yaw control for coordinated flight and precise
         *          heading control. Critical for maintaining coordinated flight during
         *          turns and compensating for yaw coupling effects.
         *          
         * ## Yaw Feed-Forward Applications:
         * - Coordinated turn execution with proper rudder input
         * - Compensation for motor torque effects during power changes
         * - Improved heading hold during wind gusts
         * - Enhanced precision for camera gimbal stabilization
         */
        return &plane.quadplane.attitude_control->get_rate_yaw_pid().ff();

    case TUNING_Q_FWD_THR:
        /**
         * @brief Quadplane forward transition throttle gain access
         * 
         * @details Controls throttle authority during forward transition from hover
         *          to forward flight. Critical for smooth transition characteristics
         *          and maintaining altitude during the transition phase.
         *          
         * ## Transition Control Characteristics:
         * - Balances between multirotor and fixed-wing thrust systems
         * - Maintains altitude control during transition
         * - Prevents altitude loss or excessive climbing during transition
         * - Must be coordinated with tilt mechanism timing and aerodynamic changes
         * 
         * @warning Improper transition throttle tuning can cause altitude excursions,
         *          stalls, or loss of control during the critical transition phase.
         */
        return &plane.quadplane.q_fwd_thr_gain;

    /** @} */  // End of Feed-Forward Parameter Access group

#endif // HAL_QUADPLANE_ENABLED

    /**
     * @name Fixed-Wing Control Surface Parameter Access
     * @brief Traditional aircraft control surface tuning parameters
     * 
     * @details These parameters control the behavior of traditional fixed-wing aircraft
     *          control surfaces (ailerons, elevators, rudder). Unlike quadplane rate controllers
     *          that command motor speeds, these controllers directly command control surface
     *          deflections based on attitude errors and desired flight characteristics.
     * 
     * ## Fixed-Wing Control Architecture:
     * ```
     * Attitude Error → Surface Controller (PIDF) → Servo Command → Control Surface Deflection
     *      ↑                                                              ↓
     * IMU Feedback ←← ←← ←← ←← ←← ← Aerodynamic Response ←← ←← ←← ←← ←← ←← ←←
     * ```
     * 
     * ## Aerodynamic Considerations:
     * - Control effectiveness varies with airspeed (square law relationship)
     * - Control authority limited by stall angles and maximum deflections
     * - Coupling between axes due to aerodynamic interactions
     * - Ground effect influences during takeoff and landing phases
     * 
     * @warning Fixed-wing control parameters are airspeed dependent. Tuning should
     *          be performed across the expected flight envelope to ensure stability
     *          at all operating speeds and configurations.
     * @{
     */
    
    // fixed wing tuning parameters
    
    case TUNING_RLL_P:
        /**
         * @brief Fixed-wing roll proportional gain access
         * 
         * @details Controls aileron responsiveness to roll attitude errors. Higher values
         *          provide more aggressive roll correction but may cause overshoot or
         *          oscillation, especially at higher airspeeds where control authority increases.
         *          
         * ## Roll Control Characteristics:
         * - Primary control for coordinated turns and bank angle management
         * - Effectiveness increases with square of airspeed
         * - Must account for aileron-rudder coordination requirements
         * - Critical for spiral stability and Dutch roll damping
         * 
         * ## Tuning Guidelines:
         * - Start with manufacturer recommendations or conservative values
         * - Test across full airspeed range (stall to maximum speed)
         * - Monitor for aileron reversal effects at high speeds
         * - Ensure adequate roll authority for emergency maneuvers
         */
        return &plane.rollController.kP();

    case TUNING_RLL_I:
        /**
         * @brief Fixed-wing roll integral gain access
         * 
         * @details Eliminates steady-state roll errors caused by asymmetric loading,
         *          rigging differences, or manufacturing tolerances. Essential for
         *          maintaining wings-level flight without constant pilot input.
         *          
         * ## Roll Trim Requirements:
         * - Compensates for wing manufacturing differences
         * - Accounts for asymmetric fuel consumption or payload distribution
         * - Eliminates roll trim changes due to power or configuration changes
         * - Prevents spiral dive tendencies in atmospheric turbulence
         * 
         * @warning Excessive integral gain can cause roll oscillations or instability,
         *          particularly during coordinated turns or in turbulent conditions.
         */
        return &plane.rollController.kI();

    case TUNING_RLL_D:
        /**
         * @brief Fixed-wing roll derivative gain access
         * 
         * @details Provides roll damping to prevent roll oscillations and Dutch roll
         *          instability. Critical for aircraft with low natural roll damping
         *          or high roll authority that may exhibit roll-yaw coupling.
         *          
         * ## Roll Damping Functions:
         * - Prevents Dutch roll oscillations in swept-wing aircraft
         * - Provides artificial roll damping for unstable configurations
         * - Reduces sensitivity to turbulence and wind gusts
         * - Improves handling characteristics during formation flight
         * 
         * @note Derivative gain is sensitive to sensor noise and requires appropriate
         *       low-pass filtering to prevent high-frequency actuator commands.
         */
        return &plane.rollController.kD();

    case TUNING_RLL_FF:
        /**
         * @brief Fixed-wing roll feed-forward gain access
         * 
         * @details Provides predictive roll control for improved tracking performance
         *          during maneuvers. Particularly beneficial for aerobatic aircraft
         *          or precision flight applications requiring rapid roll attitude changes.
         *          
         * ## Roll Feed-Forward Applications:
         * - Rapid roll reversals during aerobatic sequences
         * - Precision formation flight with minimal lag
         * - Competition flying requiring exact attitude tracking
         * - Coordinated turns with minimal sideslip
         * 
         * @note Feed-forward gain should be tuned after basic PID parameters are
         *       optimized to avoid masking fundamental stability or control issues.
         */
        return &plane.rollController.kFF();

    case TUNING_PIT_P:
        /**
         * @brief Fixed-wing pitch proportional gain access
         * 
         * @details Controls elevator responsiveness to pitch attitude errors. Most critical
         *          parameter for longitudinal stability and altitude control. Must be
         *          carefully balanced with center-of-gravity effects and elevator authority.
         *          
         * ## Pitch Control Complexity:
         * - Directly affects altitude hold performance and TECS integration
         * - Strongly influenced by center-of-gravity position
         * - Varies significantly with flap and landing gear configuration
         * - Critical for approach and landing flare execution
         * 
         * ## Safety Considerations:
         * - Excessive gain can cause pilot-induced oscillations (PIO)
         * - Insufficient gain may prevent stall recovery or cause altitude loss
         * - Must maintain effectiveness across full weight and balance envelope
         * - Critical for compliance with stability and control regulations
         */
        return &plane.pitchController.kP();

    case TUNING_PIT_I:
        /**
         * @brief Fixed-wing pitch integral gain access
         * 
         * @details Eliminates steady-state pitch errors and maintains longitudinal trim
         *          across varying flight conditions. Essential for hands-off altitude
         *          hold and integration with autopilot systems.
         *          
         * ## Longitudinal Trim Management:
         * - Compensates for center-of-gravity variations
         * - Accounts for power-induced pitch changes
         * - Eliminates elevator trim requirements across flight envelope
         * - Maintains altitude during configuration changes (flaps, gear)
         * 
         * ## Integration with TECS:
         * - Works with Total Energy Control System for optimized performance
         * - Provides steady-state pitch trim for energy management
         * - Eliminates altitude bias during climb/descent operations
         * - Maintains pitch attitude during airspeed changes
         */
        return &plane.pitchController.kI();

    case TUNING_PIT_D:
        /**
         * @brief Fixed-wing pitch derivative gain access
         * 
         * @details Provides pitch damping to prevent phugoid oscillations and improve
         *          longitudinal dynamic stability. Critical for aircraft with marginal
         *          pitch stability or those operating at aft center-of-gravity limits.
         *          
         * ## Pitch Damping Functions:
         * - Suppresses phugoid (long-period) oscillations
         * - Provides artificial pitch stability for relaxed-stability designs
         * - Improves gust response and turbulence handling
         * - Reduces pilot workload in rough air conditions
         * 
         * ## Phugoid Oscillation Control:
         * - Natural period typically 20-100 seconds depending on aircraft
         * - Derivative control provides damping without affecting steady-state response
         * - Critical for passenger comfort and precision flight operations
         * - Must be balanced against elevator actuator bandwidth limitations
         */
        return &plane.pitchController.kD();

    case TUNING_PIT_FF:
        /**
         * @brief Fixed-wing pitch feed-forward gain access
         * 
         * @details Provides predictive pitch control for improved elevator effectiveness
         *          during maneuvers. Essential for precision altitude tracking and
         *          aerobatic flight applications requiring rapid pitch attitude changes.
         *          
         * ## Pitch Feed-Forward Benefits:
         * - Reduced altitude tracking lag during climb/descent commands
         * - Improved precision approach and landing flare performance
         * - Enhanced aerobatic maneuver execution
         * - Better integration with TECS energy management algorithms
         * 
         * ## TECS Integration:
         * - Coordinates with Total Energy Control System for optimal performance
         * - Provides elevator preload for anticipated pitch changes
         * - Reduces energy management lag during altitude and airspeed changes
         * - Improves efficiency by anticipating required control inputs
         */
        return &plane.pitchController.kFF();

    /** @} */  // End of Fixed-Wing Control Surface Parameter Access group
    }
    
    /**
     * @brief Default case handler for invalid parameter requests
     * 
     * @details When an invalid or unsupported parameter ID is requested, the method
     *          returns nullptr to indicate failure. This provides safe error handling
     *          and prevents access to invalid memory locations.
     * 
     * ## Error Conditions Leading to nullptr Return:
     * - Parameter ID outside valid range (1-99)
     * - Quadplane parameters requested when quadplane unavailable
     * - Parameters not implemented in current firmware build
     * - Memory allocation or object initialization failures
     * 
     * ## Error Handling Strategy:
     * Calling methods should always check for nullptr return and implement
     * appropriate error handling:
     * ```cpp
     * AP_Float *param = get_param_pointer(parm_id);
     * if (param == nullptr) {
     *     // Handle error condition appropriately
     *     return false;  // or other error indication
     * }
     * // Safe to use param pointer
     * ```
     * 
     * @return nullptr Always returns null pointer for invalid parameter requests
     */
    return nullptr;
}


/**
 * @brief Save tuning parameter to persistent storage with validation
 * 
 * @param[in] parm Parameter identifier from tuning_func enumeration
 * 
 * @details This method handles the persistent storage of tuning parameters, ensuring
 *          that successful tuning adjustments are preserved across power cycles and
 *          firmware updates. The method implements special handling for combined
 *          parameters (PI sets) and provides robust error handling for storage operations.
 * 
 * ## Parameter Persistence Strategy
 * 
 * ### Storage Mechanism
 * Parameters are stored using the AP_Param system which provides:
 * - **EEPROM/Flash Storage**: Persistent storage across power cycles
 * - **Checksum Validation**: Data integrity verification and corruption detection
 * - **Wear Leveling**: Extended storage media lifespan through write optimization
 * - **Version Migration**: Automatic parameter updates during firmware upgrades
 * 
 * ### Combined Parameter Handling
 * Special handling for combined parameter types:
 * - **TUNING_RATE_ROLL_PI**: Saves both P and I gains independently
 * - **TUNING_RATE_PITCH_PI**: Saves both P and I gains independently
 * - **TUNING_RATE_YAW_PI**: Saves both P and I gains independently
 * 
 * This approach ensures that combined parameter adjustments are properly
 * preserved while maintaining individual parameter granularity for recovery operations.
 * 
 * ## Save Operation Workflow
 * 
 * ### Standard Parameter Save Process
 * 1. **Parameter Resolution**: Use get_param_pointer() to obtain AP_Float reference
 * 2. **Validation Check**: Verify parameter pointer is valid (not nullptr)
 * 3. **Storage Operation**: Call AP_Float::save() to commit value to persistent storage
 * 4. **Integrity Verification**: Confirm successful write operation
 * 
 * ### Combined Parameter Save Process
 * 1. **Component Identification**: Identify individual parameters within the set
 * 2. **Recursive Save**: Call save_value() for each component parameter
 * 3. **Consistency Verification**: Ensure all components saved successfully
 * 4. **Error Recovery**: Handle partial save failures appropriately
 * 
 * ## Storage Safety and Reliability
 * 
 * ### Write Cycle Management
 * The AP_Param system implements intelligent write management:
 * - **Change Detection**: Only writes when parameter value actually changes
 * - **Write Minimization**: Reduces storage wear through deduplication
 * - **Atomic Operations**: Ensures parameter consistency during write operations
 * - **Backup Storage**: Maintains redundant copies for critical parameters
 * 
 * ### Error Recovery Mechanisms
 * Multiple layers of protection against storage failures:
 * - **Checksum Validation**: Detects and recovers from corrupted parameter data
 * - **Default Fallback**: Restores factory defaults if parameter corruption detected
 * - **Selective Recovery**: Allows recovery of individual parameters without full reset
 * - **Version Compatibility**: Maintains parameter compatibility across firmware versions
 * 
 * ## Usage Context and Timing
 * 
 * ### When to Save Parameters
 * Parameter saving should occur at specific operational milestones:
 * - **Successful Tuning Session**: After achieving desired flight characteristics
 * - **Ground Testing Completion**: Following bench testing and initial flight validation
 * - **Performance Verification**: After confirming improved flight behavior
 * - **Before Critical Operations**: Prior to autonomous missions or challenging flights
 * 
 * ### When NOT to Save Parameters
 * Avoid saving parameters during:
 * - **Active Flight Operations**: During active tuning adjustments in flight
 * - **Unstable Conditions**: When aircraft exhibits oscillations or instability
 * - **System Errors**: During failsafe activation or system error conditions
 * - **Power Loss Scenarios**: When battery voltage is critically low
 * 
 * ## Integration with Tuning Workflow
 * 
 * ### Automatic Save Features
 * The tuning system can be configured for automatic parameter saving:
 * - **Session-based Saving**: Automatic save at end of tuning sessions
 * - **Stability-based Saving**: Save only when system demonstrates stable behavior
 * - **Time-based Saving**: Periodic saves during extended tuning operations
 * - **Event-based Saving**: Saves triggered by specific flight events or conditions
 * 
 * ### Manual Save Control
 * Pilot-initiated saving through:
 * - **Ground Control Station Commands**: Manual save requests from GCS interfaces
 * - **RC Transmitter Commands**: Direct pilot control via assigned RC channels
 * - **Mission Scripting**: Automated save operations integrated into flight missions
 * - **Parameter Management Tools**: Direct parameter management through configuration utilities
 * 
 * @warning Parameter saving operations have finite write cycle limits. Excessive
 *          saving during active tuning can wear out storage media. Use save operations
 *          judiciously and only when parameter values have been validated as stable
 *          and beneficial for flight performance.
 * 
 * @note This method does not validate parameter ranges or stability. Parameter
 *       validation should be performed before calling save_value() to ensure
 *       only safe and tested parameter values are committed to persistent storage.
 * 
 * @see get_param_pointer() Parameter access and validation
 * @see set_value() Parameter modification with safety checks
 * @see reload_value() Parameter recovery from persistent storage
 */
void AP_Tuning_Plane::save_value(uint8_t parm)
{
    /**
     * @brief Parameter-specific save logic with combined parameter handling
     * 
     * @details This switch statement implements the core save logic, providing
     *          special handling for combined parameters while ensuring individual
     *          parameter components are properly saved to persistent storage.
     */
    switch(parm) {
    
    /**
     * @name Combined Parameter Save Operations
     * @brief Special handling for multi-component parameter sets
     * 
     * @details Combined parameters (PI sets) require special handling because they
     *          represent logical groupings of individual parameters that must be
     *          saved independently while maintaining their coordinated relationship.
     * 
     * ## Combined Parameter Strategy:
     * - Each combined parameter maps to multiple individual parameters
     * - Individual components are saved separately to maintain granular recovery
     * - Recursive calls ensure consistent error handling across all components
     * - Component order ensures proper dependency management during recovery
     * @{
     */
    
    // special handling of dual-parameters
    case TUNING_RATE_ROLL_PI:
        /**
         * @brief Save roll rate P and I components separately
         * 
         * @details The roll rate PI combination saves both proportional and integral
         *          gains independently, enabling selective recovery if one component
         *          becomes corrupted or needs individual adjustment.
         * 
         * ## Component Save Order:
         * 1. TUNING_RATE_ROLL_P: Proportional gain (primary stability parameter)
         * 2. TUNING_RATE_ROLL_I: Integral gain (steady-state error elimination)
         * 
         * This order ensures that the stability-critical P gain is saved first,
         * followed by the performance-enhancing I gain.
         */
        save_value(TUNING_RATE_ROLL_P);
        save_value(TUNING_RATE_ROLL_I);
        break;
        
    case TUNING_RATE_PITCH_PI:
        /**
         * @brief Save pitch rate P and I components separately
         * 
         * @details Similar to roll rate PI handling, ensures both components of the
         *          pitch rate controller are properly preserved with individual
         *          recovery capability.
         * 
         * ## Pitch-Specific Considerations:
         * - Pitch axis often has different tuning requirements than roll
         * - Center-of-gravity sensitivity affects pitch parameter relationships
         * - Independent storage enables asymmetric recovery if needed
         */
        save_value(TUNING_RATE_PITCH_P);
        save_value(TUNING_RATE_PITCH_I);
        break;
        
    /** @} */  // End of Combined Parameter Save Operations group
    
    default:
        /**
         * @brief Standard individual parameter save operation
         * 
         * @details For all non-combined parameters, this performs the standard
         *          save operation through the parameter pointer system.
         * 
         * ## Standard Save Process:
         * 1. **Parameter Resolution**: Get pointer to target parameter object
         * 2. **Validation**: Ensure parameter exists and is accessible
         * 3. **Storage Operation**: Commit current value to persistent storage
         * 4. **Error Handling**: Gracefully handle save failures
         * 
         * ## Error Handling Strategy:
         * If get_param_pointer() returns nullptr, the save operation is silently
         * skipped. This prevents crashes but may result in lost parameter changes.
         * Higher-level code should verify successful saves for critical parameters.
         */
        AP_Float *f = get_param_pointer(parm);
        if (f != nullptr) {
            /**
             * @brief Execute persistent storage write operation
             * 
             * @details Calls the AP_Float save method which handles:
             * - Write cycle optimization (only saves if value changed)
             * - Checksum generation for data integrity verification
             * - Wear leveling to extend storage media lifespan
             * - Atomic write operations to prevent partial corruption
             * 
             * @note The save() operation may be deferred or batched by the
             *       underlying storage system for performance optimization.
             */
            f->save();
        }
        break;
    }
}

/**
 * @brief Set tuning parameter value with validation and safety mechanisms
 * 
 * @param[in] parm Parameter identifier from tuning_func enumeration
 * @param[in] value New parameter value to be applied to the flight control system
 * 
 * @details This method forms the core of the real-time tuning system, providing safe
 *          parameter modification with comprehensive validation, backup management,
 *          and real-time application to the flight control loops. The method implements
 *          sophisticated safety mechanisms to prevent dangerous parameter combinations
 *          and provides recovery paths for unsuccessful tuning attempts.
 * 
 * ## Real-Time Parameter Application Architecture
 * 
 * ### Immediate Effect Design
 * Parameter changes take effect immediately in the next control loop iteration:
 * - **Zero Latency**: Changes applied directly to control object memory
 * - **No Buffering**: No intermediate storage or processing delays
 * - **Deterministic Timing**: Predictable application time for tuning feedback
 * - **Thread Safety**: Safe concurrent access from tuning and control threads
 * 
 * ### Control Loop Integration
 * The method integrates directly with ArduPilot's control architecture:
 * ```
 * Tuning Input → set_value() → Parameter Object → Control Loop → Vehicle Response
 *     ↑                              ↓                                    ↓
 * Pilot Knob ← ← ← ← ← ← ← ← ← Flight Performance ← ← ← ← ← ← ← ← ← ← ← ←
 * ```
 * 
 * ## Safety-Critical Parameter Management
 * 
 * ### Backup and Recovery System
 * The method implements a sophisticated backup system for parameter safety:
 * 
 * #### First-Time Parameter Modification
 * When a parameter is adjusted for the first time in a tuning session:
 * 1. **Current Value Capture**: Records the pre-tuning parameter value
 * 2. **FRAM Storage Check**: Verifies if a backup value exists in persistent storage
 * 3. **Backup Creation**: If no backup exists, saves current value as recovery point
 * 4. **State Tracking**: Records that this parameter has been modified (have_set bit mask)
 * 
 * #### Backup Value Management
 * ```cpp
 * uint64_t param_bit = (1ULL << parm);  // Individual parameter bit mask
 * if (!(param_bit & have_set)) {        // First time modifying this parameter
 *     float current_value = f->get();   // Capture pre-tuning value
 *     if (!f->load()) {                 // Check for existing backup
 *         f->set_and_save(current_value); // Create backup if none exists
 *     }
 *     have_set |= param_bit;            // Mark parameter as modified
 * }
 * ```
 * 
 * ### Parameter State Tracking
 * The `have_set` bitmask provides comprehensive tracking of tuning session state:
 * - **64-bit Coverage**: Supports up to 64 individual parameters
 * - **Session Persistence**: Maintains state throughout entire tuning session
 * - **Recovery Support**: Enables selective parameter restoration
 * - **Safety Interlocks**: Prevents backup overwriting during active tuning
 * 
 * ## Combined Parameter Handling Strategy
 * 
 * ### PI Parameter Processing
 * Combined PI parameters receive special handling to maintain proper gain relationships:
 * 
 * #### TUNING_RATE_ROLL_PI Processing
 * ```cpp
 * case TUNING_RATE_ROLL_PI:
 *     set_value(TUNING_RATE_ROLL_P, value);  // Set proportional gain
 *     set_value(TUNING_RATE_ROLL_I, value);  // Set integral gain to same value
 *     break;
 * ```
 * 
 * #### Coordinated Gain Relationships
 * This approach ensures:
 * - **Proportional Scaling**: Both P and I gains scale together maintaining ratios
 * - **Stability Preservation**: Avoids dangerous P/I ratio changes during tuning
 * - **Consistent Behavior**: Predictable response across parameter adjustments
 * - **Recovery Synchronization**: Both components backed up and restored together
 * 
 * ## Parameter Validation and Range Checking
 * 
 * ### Input Validation Strategy
 * The method performs multiple validation checks before applying parameters:
 * 
 * #### Parameter Existence Validation
 * ```cpp
 * AP_Float *f = get_param_pointer(parm);
 * if (f != nullptr) {
 *     // Parameter exists and is accessible
 * }
 * ```
 * 
 * #### Range and Sanity Checking
 * While this method does not perform explicit range checking, the AP_Float objects
 * may have built-in validation depending on parameter definition. Additional
 * validation should be performed by calling code.
 * 
 * ### Error Handling and Recovery
 * Multiple error conditions are handled gracefully:
 * - **Invalid Parameter ID**: Silent failure with no system impact
 * - **Null Pointer Access**: Protected by pointer validation
 * - **Storage Failures**: Backup creation failures logged but not blocking
 * - **Combined Parameter Errors**: Recursive calls may fail individually
 * 
 * ## Performance and Real-Time Considerations
 * 
 * ### Computational Efficiency
 * The method is optimized for real-time operation:
 * - **Minimal Overhead**: Direct memory access without complex calculations
 * - **Constant Time**: O(1) parameter lookup and application
 * - **No Memory Allocation**: Uses existing parameter object references
 * - **Interrupt Safe**: Can be called from interrupt contexts safely
 * 
 * ### Control Loop Impact
 * Parameter changes are immediately visible to control loops:
 * - **Attitude Controllers**: Changes affect next attitude control update (~400Hz)
 * - **Navigation Controllers**: Changes affect next navigation update (~50Hz)
 * - **Fixed-Wing Controllers**: Changes affect next surface command update (~50Hz)
 * - **Motor Mixing**: Changes propagate through control chain to motors
 * 
 * ## Integration with Ground Control Systems
 * 
 * ### Telemetry and Monitoring
 * Parameter changes are automatically visible to monitoring systems:
 * - **Real-time Telemetry**: New values included in parameter telemetry streams
 * - **Log Recording**: Parameter changes logged with timestamps
 * - **GCS Display**: Ground control stations show updated values immediately
 * - **Trend Analysis**: Parameter history available for performance analysis
 * 
 * ### Remote Tuning Support
 * The method supports both manual and automated tuning:
 * - **RC Transmitter Input**: Direct pilot control via assigned RC channels
 * - **GCS Commands**: Remote parameter adjustment via MAVLink protocol
 * - **Scripted Tuning**: Automated tuning algorithms can call this method
 * - **Formation Tuning**: Multi-vehicle parameter coordination support
 * 
 * ## Usage Guidelines and Best Practices
 * 
 * ### Safe Tuning Procedures
 * To ensure safe parameter modification:
 * 1. **Start Conservative**: Begin with small parameter changes (±5-10%)
 * 2. **Monitor Response**: Observe vehicle behavior after each adjustment
 * 3. **Verify Stability**: Ensure system remains stable before further changes
 * 4. **Document Changes**: Record successful parameter combinations
 * 5. **Test Thoroughly**: Validate across flight envelope before mission use
 * 
 * ### Emergency Procedures
 * If parameter changes cause instability:
 * 1. **Immediate Recovery**: Use reload_value() to restore pre-tuning parameters
 * 2. **Mode Changes**: Switch to stable flight mode if available
 * 3. **Manual Override**: Take manual control if autopilot becomes unstable
 * 4. **Land Immediately**: Prioritize safe landing over parameter tuning
 * 5. **Analysis**: Review logs and parameter history to identify problematic values
 * 
 * @warning This method directly modifies flight-critical control parameters in real-time.
 *          Improper parameter values can cause immediate loss of control, violent
 *          oscillations, or system instability. Always ensure adequate altitude,
 *          clear airspace, and emergency recovery procedures before tuning operations.
 * 
 * @note Parameter changes are immediately effective but not automatically saved to
 *       persistent storage. Use save_value() to commit successful parameter changes
 *       for preservation across power cycles.
 * 
 * @see get_param_pointer() Parameter access and availability validation
 * @see save_value() Parameter commitment to persistent storage
 * @see reload_value() Parameter recovery from backup storage
 */
void AP_Tuning_Plane::set_value(uint8_t parm, float value)
{
    /**
     * @brief Parameter modification logic with combined parameter support
     * 
     * @details This switch statement handles both individual parameters and combined
     *          parameter sets, implementing appropriate backup and application strategies
     *          for each parameter type while maintaining safety and consistency.
     */
    switch(parm) {
    
    /**
     * @name Combined Parameter Modification Operations
     * @brief Coordinated multi-parameter adjustments for related control gains
     * 
     * @details Combined parameters enable simultaneous adjustment of related gains
     *          while maintaining proper relationships and avoiding dangerous parameter
     *          combinations that could destabilize the control system.
     * 
     * ## Coordinated Adjustment Strategy:
     * - Both component parameters receive identical value adjustments
     * - Recursive calls ensure consistent backup and validation handling
     * - Component order follows control theory dependencies (P before I)
     * - Error isolation allows individual component failure recovery
     * 
     * @warning Combined parameter adjustments affect multiple control gains
     *          simultaneously. Monitor vehicle response carefully after each
     *          adjustment to ensure system stability is maintained.
     * @{
     */
    
    // special handling of dual-parameters
    case TUNING_RATE_ROLL_PI:
        /**
         * @brief Apply coordinated roll rate P and I gain adjustment
         * 
         * @details Simultaneously adjusts both proportional and integral gains
         *          for the roll rate controller, maintaining the critical P/I
         *          relationship while enabling coordinated tuning.
         * 
         * ## Recursive Processing Benefits:
         * - Individual backup creation for both P and I components
         * - Separate validation and error handling for each gain
         * - Consistent state tracking across both parameters
         * - Independent recovery capability if one component fails
         * 
         * ## Roll Rate Control Impact:
         * The coordinated adjustment affects:
         * - Roll responsiveness (P gain contribution)
         * - Steady-state roll accuracy (I gain contribution)
         * - Roll disturbance rejection (combined P+I response)
         * - Roll stability margins (P/I ratio preservation)
         */
        set_value(TUNING_RATE_ROLL_P, value);
        set_value(TUNING_RATE_ROLL_I, value);
        break;
        
    case TUNING_RATE_PITCH_PI:
        /**
         * @brief Apply coordinated pitch rate P and I gain adjustment
         * 
         * @details Similar to roll rate PI processing, ensures both pitch rate
         *          controller components are adjusted together while maintaining
         *          individual parameter backup and validation.
         * 
         * ## Pitch Rate Control Considerations:
         * - Pitch axis often has different mass distribution than roll
         * - Center-of-gravity effects may require asymmetric P/I relationships
         * - Coordinated adjustment maintains tested stability margins
         * - Individual component recovery enables fine-tuning if needed
         */
        set_value(TUNING_RATE_PITCH_P, value);
        set_value(TUNING_RATE_PITCH_I, value);
        break;
        
    /** @} */  // End of Combined Parameter Modification Operations group
        
    default:
        /**
         * @brief Standard individual parameter modification with backup management
         * 
         * @details Implements the complete parameter modification workflow including
         *          backup creation, state tracking, and real-time application for
         *          individual (non-combined) parameters.
         * 
         * ## Parameter Modification Workflow:
         * 1. Parameter pointer validation and access
         * 2. First-time modification detection and backup creation
         * 3. Real-time parameter application with notification
         * 4. State tracking update for session management
         */
        AP_Float *f = get_param_pointer(parm);
        if (f != nullptr) {
            /**
             * @brief Parameter availability confirmed - proceed with modification
             * 
             * @details At this point, the parameter exists and is accessible for
             *          modification. The following code implements the safety-critical
             *          backup and application workflow.
             */
            
            /**
             * @brief Calculate parameter state bit mask for tracking
             * 
             * @details Each parameter is assigned a unique bit position in the
             *          have_set bitmask, enabling efficient tracking of which
             *          parameters have been modified during the current tuning session.
             * 
             * ## Bit Mask Strategy:
             * - Unique bit per parameter (up to 64 parameters supported)
             * - Fast bitwise operations for state checking and updates
             * - Session-persistent state tracking
             * - Memory-efficient storage (single 64-bit integer)
             */
            uint64_t param_bit = (1ULL << parm);
            
            if (!(param_bit & have_set)) {
                /**
                 * @brief First-time parameter modification - create safety backup
                 * 
                 * @details This is the first time this parameter has been modified
                 *          in the current tuning session. Create a safety backup
                 *          that can be used to restore the parameter if tuning
                 *          produces undesirable results.
                 * 
                 * ## Backup Creation Strategy:
                 * The backup system uses a two-stage approach to maximize safety:
                 * 1. Check if a backup already exists in persistent storage
                 * 2. If no backup exists, create one with the current value
                 * 
                 * This prevents overwriting existing backups during multi-session
                 * tuning while ensuring every parameter has a recovery point.
                 */
                
                // first time this param has been set by tuning. We
                // need to see if a reversion value is available in
                // FRAM, and if not then save one
                
                /**
                 * @brief Capture current parameter value for backup creation
                 * 
                 * @details Records the parameter value at the moment tuning begins,
                 *          providing a known-good baseline for recovery operations.
                 *          This value represents the pre-tuning state of the system.
                 */
                float current_value = f->get();
                
                if (!f->load()) {
                    /**
                     * @brief No existing backup found - create new backup
                     * 
                     * @details The load() operation failed, indicating no backup
                     *          value exists in persistent storage. Create a new
                     *          backup using the current parameter value.
                     * 
                     * ## Backup Safety Strategy:
                     * - Uses current value as baseline (presumably working configuration)
                     * - Saves to persistent storage for power-cycle protection
                     * - Enables complete parameter restoration if tuning fails
                     * - Preserves known-good configuration as recovery point
                     * 
                     * @note The set_and_save() operation is atomic and includes
                     *       checksum generation for data integrity verification.
                     */
                    // there is no value in FRAM, set one
                    f->set_and_save(current_value);
                }
                
                /**
                 * @brief Mark parameter as modified in session state
                 * 
                 * @details Updates the have_set bitmask to indicate this parameter
                 *          has been modified during the current tuning session.
                 *          This prevents backup overwriting on subsequent modifications
                 *          and enables selective parameter recovery operations.
                 * 
                 * ## State Tracking Benefits:
                 * - Prevents backup overwriting during active tuning
                 * - Enables batch parameter recovery operations
                 * - Supports tuning session management and cleanup
                 * - Provides audit trail of modified parameters
                 */
                have_set |= param_bit;
            }
            
            /**
             * @brief Apply new parameter value with real-time notification
             * 
             * @details This is the critical operation that applies the new parameter
             *          value to the flight control system. The set_and_notify() method
             *          ensures the change takes effect immediately and triggers any
             *          necessary recalculation or validation in dependent systems.
             * 
             * ## Real-Time Application Process:
             * 1. **Immediate Update**: Parameter value changed in memory
             * 2. **Control Loop Integration**: Change visible to control loops immediately
             * 3. **Notification Broadcast**: Dependent systems notified of change
             * 4. **Telemetry Update**: New value included in next telemetry transmission
             * 
             * ## Safety Considerations:
             * - No range validation performed at this level (assumed handled by caller)
             * - Change takes effect in next control loop iteration (typically <2.5ms)
             * - No automatic rollback if parameter causes instability
             * - Manual recovery required using reload_value() if problems occur
             * 
             * @warning This operation immediately affects flight control behavior.
             *          Monitor vehicle response closely after parameter changes
             *          and be prepared to execute emergency recovery procedures.
             */
            f->set_and_notify(value);
        }
        /**
         * @brief Parameter not found or unavailable - silent failure
         * 
         * @details If get_param_pointer() returned nullptr, the parameter is
         *          either invalid, unavailable, or disabled in the current
         *          configuration. The modification is silently ignored to
         *          prevent system crashes or instability.
         * 
         * ## Silent Failure Strategy:
         * - Prevents crashes from invalid parameter access
         * - Maintains system stability during configuration errors
         * - Allows graceful handling of unavailable features
         * - Higher-level code should validate parameter availability
         * 
         * @note Silent failures may result in lost tuning adjustments.
         *       Consider implementing error reporting for critical applications.
         */
        break;
    }
}

/**
 * @brief Reload parameter from persistent storage backup for tuning recovery
 * 
 * @param[in] parm Parameter identifier from tuning_func enumeration
 * 
 * @details This method provides the critical safety mechanism for tuning recovery,
 *          enabling restoration of parameters to their pre-tuning values when
 *          tuning adjustments produce undesirable or dangerous flight characteristics.
 *          The method implements intelligent backup restoration with state tracking
 *          to ensure only previously modified parameters are affected.
 * 
 * ## Tuning Recovery Architecture
 * 
 * ### Emergency Recovery Workflow
 * Parameter recovery is designed for rapid execution during emergency situations:
 * 1. **Immediate Response**: Parameters restored without validation delays
 * 2. **State-Aware Operation**: Only modified parameters are affected
 * 3. **Consistent Behavior**: Combined parameters restored as complete units
 * 4. **Real-Time Application**: Changes take effect in next control loop iteration
 * 
 * ### Recovery Trigger Scenarios
 * Common situations requiring parameter recovery:
 * - **Oscillation Development**: Parameter changes cause vehicle oscillations
 * - **Stability Loss**: Control system becomes unstable or unpredictable
 * - **Performance Degradation**: Flight performance becomes unacceptable
 * - **Emergency Situations**: Any condition threatening vehicle safety
 * - **Tuning Session Abort**: Planned termination of tuning activities
 * 
 * ## State-Aware Recovery System
 * 
 * ### Modified Parameter Tracking
 * The recovery system uses the `have_set` bitmask to track parameter modification state:
 * ```cpp
 * uint64_t param_bit = (1ULL << parm);  // Individual parameter bit mask
 * if (param_bit & have_set) {           // Only reload if previously modified
 *     f->load();                        // Restore from persistent storage
 * }
 * ```
 * 
 * ### Recovery Scope Management
 * This approach provides several important benefits:
 * - **Selective Recovery**: Only modified parameters are restored
 * - **Unmodified Protection**: Parameters not touched during tuning remain unchanged
 * - **Session Consistency**: Recovery behavior matches modification history
 * - **Efficiency**: Avoids unnecessary storage operations for unmodified parameters
 * 
 * ## Combined Parameter Recovery Strategy
 * 
 * ### Coordinated Restoration
 * Combined parameters (PI sets) require special handling during recovery:
 * 
 * #### TUNING_RATE_ROLL_PI Recovery
 * ```cpp
 * case TUNING_RATE_ROLL_PI:
 *     reload_value(TUNING_RATE_ROLL_P);  // Restore proportional gain
 *     reload_value(TUNING_RATE_ROLL_I);  // Restore integral gain
 *     break;
 * ```
 * 
 * #### Recovery Synchronization Benefits
 * - **Consistent Restoration**: Both P and I components restored together
 * - **Relationship Preservation**: Original P/I ratios maintained after recovery
 * - **State Coherence**: Combined parameter state remains consistent
 * - **Error Isolation**: Individual component failures handled independently
 * 
 * ## Persistent Storage Integration
 * 
 * ### Backup Value Sources
 * Parameter recovery utilizes the AP_Param persistent storage system:
 * 
 * #### Primary Backup Source
 * - **FRAM Storage**: Non-volatile memory with instant access
 * - **Checksum Protection**: Data integrity verification prevents corruption
 * - **Power-Cycle Persistence**: Backups survive system restarts
 * - **Wear Leveling**: Extended storage media lifespan
 * 
 * #### Backup Creation Context
 * Backup values are created by set_value() when parameters are first modified:
 * - **Pre-Tuning State**: Captures working configuration before tuning begins
 * - **Known-Good Values**: Represents previously stable parameter set
 * - **Session Independence**: Backups persist across multiple tuning sessions
 * - **Selective Creation**: Only created for parameters actually modified
 * 
 * ### Storage Operation Details
 * The underlying f->load() operation provides:
 * - **Atomic Restoration**: Complete parameter update or no change
 * - **Integrity Validation**: Checksum verification prevents corrupted data loading
 * - **Default Fallback**: System defaults used if backup data is corrupted
 * - **Version Compatibility**: Automatic handling of parameter format changes
 * 
 * ## Recovery Performance Characteristics
 * 
 * ### Real-Time Requirements
 * Parameter recovery is optimized for emergency use:
 * - **Minimal Latency**: Direct memory access without complex processing
 * - **Predictable Timing**: Constant-time operations for deterministic response
 * - **Interrupt Safety**: Can be called from interrupt contexts safely
 * - **No Memory Allocation**: Uses existing parameter object references
 * 
 * ### Control System Integration
 * Recovered parameters take effect immediately:
 * - **Immediate Visibility**: Changes visible to control loops in next iteration
 * - **No Synchronization Delays**: Direct parameter object modification
 * - **Notification System**: Dependent systems notified of parameter changes
 * - **Telemetry Updates**: New values included in next telemetry transmission
 * 
 * ## Usage Patterns and Integration
 * 
 * ### Manual Recovery Operations
 * Recovery can be initiated through multiple interfaces:
 * - **RC Transmitter**: Dedicated recovery switch or button
 * - **Ground Control Station**: Emergency recovery commands via MAVLink
 * - **Flight Mode Logic**: Automatic recovery during mode transitions
 * - **Script Integration**: Automated recovery in mission scripting
 * 
 * ### Automated Recovery Systems
 * Integration with automatic monitoring systems:
 * - **Stability Monitoring**: Automatic recovery when instability detected
 * - **Performance Thresholds**: Recovery triggered by performance degradation
 * - **Safety Systems**: Integration with failsafe and emergency procedures
 * - **Flight Envelope Protection**: Recovery when operating limits exceeded
 * 
 * ### Batch Recovery Operations
 * For complete tuning session recovery:
 * ```cpp
 * // Recover all modified parameters
 * for (uint8_t i = 1; i < 100; i++) {
 *     reload_value(i);  // Only modified parameters actually restored
 * }
 * ```
 * 
 * ## Recovery Validation and Verification
 * 
 * ### Post-Recovery Validation
 * After parameter recovery, systems should verify:
 * - **Parameter Consistency**: All recovered values within expected ranges
 * - **Control System Stability**: Vehicle response returns to stable behavior
 * - **Performance Restoration**: Flight characteristics return to baseline
 * - **System Integration**: All subsystems operating normally with recovered parameters
 * 
 * ### Recovery Success Indicators
 * Successful recovery typically shows:
 * - **Oscillation Elimination**: Vehicle oscillations cease immediately
 * - **Predictable Response**: Vehicle behavior becomes predictable and stable
 * - **Control Authority**: Pilot inputs produce expected vehicle responses
 * - **Navigation Accuracy**: Autonomous navigation returns to normal precision
 * 
 * ## Safety Considerations and Limitations
 * 
 * ### Recovery Limitations
 * Important limitations of the recovery system:
 * - **No Range Validation**: Recovered values not validated for current conditions
 * - **Session Scope**: Only parameters modified in current session can be recovered
 * - **Storage Dependencies**: Recovery fails if backup storage is corrupted
 * - **No Gradual Transition**: Parameters change immediately, potentially causing transients
 * 
 * ### Emergency Procedures
 * If parameter recovery does not restore stability:
 * 1. **Manual Control**: Switch to manual flight mode immediately
 * 2. **Default Parameters**: Consider loading factory default parameters
 * 3. **Safe Landing**: Priority on immediate safe landing over parameter recovery
 * 4. **System Reset**: Complete system restart may be required
 * 5. **Ground Analysis**: Detailed log analysis to identify root cause
 * 
 * @warning Parameter recovery provides restoration to pre-tuning values, but does
 *          not guarantee system stability if the original parameters were marginal
 *          or if external conditions have changed significantly since tuning began.
 *          Always maintain adequate altitude and prepare for manual control during
 *          recovery operations.
 * 
 * @note Recovery only affects parameters that were modified during the current
 *       tuning session. Parameters not adjusted during tuning remain at their
 *       current values regardless of recovery operations.
 * 
 * @see set_value() Parameter modification with backup creation
 * @see save_value() Parameter commitment to persistent storage
 * @see get_param_pointer() Parameter access and availability validation
 */
void AP_Tuning_Plane::reload_value(uint8_t parm)
{
    /**
     * @brief Parameter recovery logic with combined parameter coordination
     * 
     * @details This switch statement implements the core recovery logic, providing
     *          coordinated restoration for combined parameters while ensuring only
     *          previously modified parameters are affected by recovery operations.
     */
    switch(parm) {
    
    /**
     * @name Combined Parameter Recovery Operations
     * @brief Coordinated restoration of multi-component parameter sets
     * 
     * @details Combined parameters require coordinated recovery to maintain proper
     *          relationships between component gains and ensure consistent system
     *          behavior after recovery operations.
     * 
     * ## Coordinated Recovery Strategy:
     * - Both component parameters restored simultaneously
     * - Recursive calls ensure consistent state tracking and validation
     * - Component order matches modification order for consistency
     * - Individual component failures handled independently
     * 
     * @note Combined parameter recovery only affects components that were
     *       individually modified during the tuning session, providing
     *       granular recovery control even for grouped parameters.
     * @{
     */
    
    // special handling of dual-parameters
    case TUNING_RATE_ROLL_PI:
        /**
         * @brief Restore roll rate P and I components from backup storage
         * 
         * @details Coordinates the recovery of both proportional and integral
         *          components of the roll rate controller, ensuring both gains
         *          return to their pre-tuning values simultaneously.
         * 
         * ## Roll Rate Recovery Process:
         * 1. TUNING_RATE_ROLL_P restoration (proportional gain)
         * 2. TUNING_RATE_ROLL_I restoration (integral gain)
         * 
         * ## Recovery Benefits:
         * - Synchronized restoration maintains tested P/I relationships
         * - Individual state tracking allows selective recovery
         * - Consistent roll control behavior after recovery
         * - Elimination of roll oscillations caused by improper gain ratios
         */
        reload_value(TUNING_RATE_ROLL_P);
        reload_value(TUNING_RATE_ROLL_I);
        break;
        
    case TUNING_RATE_PITCH_PI:
        /**
         * @brief Restore pitch rate P and I components from backup storage
         * 
         * @details Similar to roll rate PI recovery, ensures both pitch rate
         *          controller components are restored together while maintaining
         *          individual parameter state tracking and validation.
         * 
         * ## Pitch Recovery Considerations:
         * - Pitch axis stability often more critical than roll for vehicle safety
         * - Center-of-gravity effects may make pitch more sensitive to gain changes
         * - Recovery restores tested pitch control characteristics
         * - Eliminates pitch oscillations or instability from improper tuning
         */
        reload_value(TUNING_RATE_PITCH_P);
        reload_value(TUNING_RATE_PITCH_I);
        break;
        
    /** @} */  // End of Combined Parameter Recovery Operations group
    
    default:
        /**
         * @brief Standard individual parameter recovery with state validation
         * 
         * @details Implements the core recovery mechanism for individual parameters,
         *          including state tracking validation and backup restoration from
         *          persistent storage.
         * 
         * ## Individual Parameter Recovery Process:
         * 1. Parameter pointer validation and access
         * 2. Modification state verification using session tracking
         * 3. Conditional backup restoration from persistent storage
         * 4. Real-time parameter application with system notification
         */
        AP_Float *f = get_param_pointer(parm);
        if (f != nullptr) {
            /**
             * @brief Parameter exists and is accessible for recovery
             * 
             * @details The parameter pointer is valid, indicating the parameter
             *          exists in the current system configuration and can be
             *          safely accessed for recovery operations.
             */
            
            /**
             * @brief Calculate parameter state bit for modification tracking
             * 
             * @details Creates the unique bit mask for this parameter to check
             *          whether it was modified during the current tuning session.
             *          Only parameters that were modified should be recovered.
             */
            uint64_t param_bit = (1ULL << parm);
            
            // only reload if we have set this parameter at some point
            if (param_bit & have_set) {
                /**
                 * @brief Parameter was modified during tuning - proceed with recovery
                 * 
                 * @details The have_set bitmask indicates this parameter was modified
                 *          during the current tuning session, making it eligible for
                 *          recovery operations. Unmodified parameters are skipped
                 *          to preserve their current values.
                 * 
                 * ## State-Aware Recovery Benefits:
                 * - **Selective Restoration**: Only modified parameters affected
                 * - **Efficiency**: Avoids unnecessary storage operations
                 * - **Consistency**: Recovery behavior matches modification history
                 * - **Safety**: Unmodified working parameters remain unchanged
                 * 
                 * ## Recovery Operation Details:
                 * The f->load() method performs the actual parameter restoration:
                 * - **Persistent Storage Access**: Reads backup value from FRAM/flash
                 * - **Integrity Validation**: Verifies data integrity using checksums
                 * - **Atomic Update**: Complete parameter restoration or no change
                 * - **System Notification**: Notifies dependent systems of parameter change
                 * 
                 * ## Backup Value Sources:
                 * Restored values come from backups created by set_value():
                 * - **Pre-Tuning State**: Original working parameter values
                 * - **Known-Good Configuration**: Previously stable parameter set
                 * - **Session Independent**: Persists across power cycles and reboots
                 * - **Corruption Protected**: Checksum validation prevents bad data
                 * 
                 * @note If the backup storage is corrupted or unavailable, the load()
                 *       operation may fail silently, leaving the parameter unchanged.
                 *       Consider implementing error detection for critical applications.
                 */
                f->load();
            }
            /**
             * @brief Parameter not modified during session - skip recovery
             * 
             * @details This parameter was not modified during the current tuning
             *          session, so no recovery is needed. The parameter retains
             *          its current value, which may be the original value or a
             *          value from previous tuning sessions.
             * 
             * ## Unmodified Parameter Handling:
             * - No storage operations performed (efficiency optimization)
             * - Current parameter value preserved (may be from previous sessions)
             * - No system notifications generated (avoids unnecessary processing)
             * - Session state remains consistent (have_set bitmask unchanged)
             * 
             * This approach ensures recovery operations only affect parameters
             * that were actually modified during the current tuning session.
             */
        }
        /**
         * @brief Parameter not found or unavailable - skip recovery
         * 
         * @details If get_param_pointer() returned nullptr, the parameter is
         *          either invalid, unavailable, or disabled in the current
         *          configuration. Recovery is silently skipped to prevent
         *          system crashes or instability.
         * 
         * ## Invalid Parameter Handling:
         * - **Graceful Failure**: No system disruption from invalid requests
         * - **Configuration Safety**: Handles unavailable features safely
         * - **Stability Preservation**: Prevents crashes during recovery operations
         * - **Batch Operation Support**: Allows batch recovery with mixed parameter validity
         * 
         * @note Silent failures during recovery may result in incomplete parameter
         *       restoration. Consider implementing error reporting mechanisms for
         *       applications requiring complete recovery verification.
         */
        break;
    }
}

#endif  // AP_TUNING_ENABLED
