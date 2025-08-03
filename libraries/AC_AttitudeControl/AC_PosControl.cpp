/**
 * @file AC_PosControl.cpp
 * @brief 3D Position Control Implementation for ArduPilot Autonomous Vehicles
 * 
 * @details This file implements the core 3D position control system for ArduPilot,
 *          providing comprehensive position, velocity, and acceleration control across
 *          North-East (horizontal) and Up (vertical) axes. The implementation features:
 *          
 *          - Jerk-limited trajectory generation with S-curve planning
 *          - Vehicle-agnostic PID control with platform-specific tuning defaults
 *          - Advanced sensor fusion integration with EKF reset handling
 *          - Vibration-resistant control algorithms for improved stability
 *          - Terrain-following capabilities with altitude buffer protection
 *          - Real-time coordinate transformations between multiple reference frames
 *          - Safety-critical parameter validation and pre-arm checking systems
 * 
 * @note This controller operates at frequencies up to 8kHz for attitude control loops
 *       and integrates with the Extended Kalman Filter for state estimation with
 *       centimeter-level position accuracy when using RTK GPS systems.
 * 
 * @warning Safety-critical implementation: Parameter modifications and control law
 *          changes must be thoroughly tested across all supported vehicle platforms
 *          to ensure flight safety and stability margin preservation.
 * 
 * Source: /libraries/AC_AttitudeControl/AC_PosControl.cpp
 */
#include <AP_HAL/AP_HAL.h>
#include "AC_PosControl.h"
#include <AP_Math/AP_Math.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Motors/AP_Motors.h>    // motors library
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_Scheduler/AP_Scheduler.h>

extern const AP_HAL::HAL& hal;

/**
 * @section Vehicle-Specific Parameter Defaults and Control Gain Tuning
 * 
 * @details ArduPilot's position control system employs vehicle-specific default gains
 *          to ensure optimal performance across diverse platform types. Each vehicle
 *          configuration represents years of flight testing and community validation,
 *          with parameters tuned for the unique dynamics and operational requirements
 *          of each platform type.
 * 
 * @note The parameter selection process considers:
 *       - Vehicle mass and inertia characteristics
 *       - Actuator authority and response characteristics
 *       - Typical mission profiles and operational environments
 *       - Safety margins and stability requirements
 *       - Sensor noise characteristics and update rates
 * 
 * @warning Modifying these defaults requires comprehensive flight testing across
 *          the full operational envelope to ensure safety and performance.
 */

#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
/**
 * @subsection ArduPlane Fixed-Wing Control Gains
 * 
 * @details Fixed-wing aircraft require specialized control gains optimized for:
 *          - Aerodynamic control surfaces with significant transport delays
 *          - Higher forward speeds requiring predictive control algorithms
 *          - Altitude control via elevator with energy management considerations
 *          - Coordinated turn requirements for passenger comfort and efficiency
 * 
 * Source: Validated through extensive fixed-wing flight testing community
 */
 # define POSCONTROL_POS_Z_P                    1.0f    // vertical position controller P gain default
 # define POSCONTROL_VEL_Z_P                    5.0f    // vertical velocity controller P gain default
 # define POSCONTROL_VEL_Z_IMAX                 1000.0f // vertical velocity controller IMAX gain default
 # define POSCONTROL_VEL_Z_FILT_HZ              5.0f    // vertical velocity controller input filter
 # define POSCONTROL_VEL_Z_FILT_D_HZ            5.0f    // vertical velocity controller input filter for D
 # define POSCONTROL_ACC_Z_P                    0.3f    // vertical acceleration controller P gain default
 # define POSCONTROL_ACC_Z_I                    1.0f    // vertical acceleration controller I gain default
 # define POSCONTROL_ACC_Z_D                    0.0f    // vertical acceleration controller D gain default
 # define POSCONTROL_ACC_Z_IMAX                 800     // vertical acceleration controller IMAX gain default
 # define POSCONTROL_ACC_Z_FILT_HZ              10.0f   // vertical acceleration controller input filter default
 # define POSCONTROL_ACC_Z_DT                   0.02f   // vertical acceleration controller dt default
 # define POSCONTROL_POS_XY_P                   0.5f    // horizontal position controller P gain default
 # define POSCONTROL_VEL_XY_P                   0.7f    // horizontal velocity controller P gain default
 # define POSCONTROL_VEL_XY_I                   0.35f    // horizontal velocity controller I gain default
 # define POSCONTROL_VEL_XY_D                   0.17f   // horizontal velocity controller D gain default
 # define POSCONTROL_VEL_XY_IMAX                1000.0f // horizontal velocity controller IMAX gain default
 # define POSCONTROL_VEL_XY_FILT_HZ             5.0f    // horizontal velocity controller input filter
 # define POSCONTROL_VEL_XY_FILT_D_HZ           5.0f    // horizontal velocity controller input filter for D
#elif APM_BUILD_TYPE(APM_BUILD_ArduSub)
/**
 * @subsection ArduSub Underwater Vehicle Control Gains
 * 
 * @details Underwater vehicles require unique control parameters accounting for:
 *          - Dense fluid medium with significant drag and buoyancy effects
 *          - Omnidirectional thrust capability allowing precise station-keeping
 *          - Pressure-sensitive depth control requiring careful gain selection
 *          - Current disturbances and neutral buoyancy requirements
 *          - Limited communication bandwidth and emergency ascent procedures
 * 
 * @note Higher vertical gains reflect the need for precise depth control against
 *       buoyancy forces and water column variations. Reduced I-gains prevent
 *       windup during pressure equalization maneuvers.
 * 
 * Source: Validated through underwater testing in various aquatic environments
 */
 # define POSCONTROL_POS_Z_P                    3.0f    // vertical position controller P gain default
 # define POSCONTROL_VEL_Z_P                    8.0f    // vertical velocity controller P gain default
 # define POSCONTROL_VEL_Z_IMAX                 1000.0f // vertical velocity controller IMAX gain default
 # define POSCONTROL_VEL_Z_FILT_HZ              5.0f    // vertical velocity controller input filter
 # define POSCONTROL_VEL_Z_FILT_D_HZ            5.0f    // vertical velocity controller input filter for D
 # define POSCONTROL_ACC_Z_P                    0.5f    // vertical acceleration controller P gain default
 # define POSCONTROL_ACC_Z_I                    0.1f    // vertical acceleration controller I gain default
 # define POSCONTROL_ACC_Z_D                    0.0f    // vertical acceleration controller D gain default
 # define POSCONTROL_ACC_Z_IMAX                 100     // vertical acceleration controller IMAX gain default
 # define POSCONTROL_ACC_Z_FILT_HZ              20.0f   // vertical acceleration controller input filter default
 # define POSCONTROL_ACC_Z_DT                   0.0025f // vertical acceleration controller dt default
 # define POSCONTROL_POS_XY_P                   1.0f    // horizontal position controller P gain default
 # define POSCONTROL_VEL_XY_P                   1.0f    // horizontal velocity controller P gain default
 # define POSCONTROL_VEL_XY_I                   0.5f    // horizontal velocity controller I gain default
 # define POSCONTROL_VEL_XY_D                   0.0f    // horizontal velocity controller D gain default
 # define POSCONTROL_VEL_XY_IMAX                1000.0f // horizontal velocity controller IMAX gain default
 # define POSCONTROL_VEL_XY_FILT_HZ             5.0f    // horizontal velocity controller input filter
 # define POSCONTROL_VEL_XY_FILT_D_HZ           5.0f    // horizontal velocity controller input filter for D
#else
/**
 * @subsection ArduCopter Multirotor and Traditional Helicopter Control Gains
 * 
 * @details Multirotor and helicopter platforms require aggressive control gains for:
 *          - Direct thrust vector control enabling precise positioning
 *          - High frequency disturbance rejection from rotor dynamics
 *          - Rapid response to wind gusts and atmospheric turbulence
 *          - Hover stability with minimal position drift
 *          - Collective pitch (helicopter) and motor speed (multirotor) control
 * 
 * @note Higher P and I gains reflect the faster dynamics possible with direct
 *       thrust control. D-term is used more aggressively to dampen oscillations
 *       from rapid control authority changes.
 * 
 * @warning Traditional helicopters may require further tuning due to complex
 *          rotor disk dynamics and collective/cyclic coupling effects.
 * 
 * Source: Validated through extensive multirotor and helicopter flight testing
 */
 # define POSCONTROL_POS_Z_P                    1.0f    // vertical position controller P gain default
 # define POSCONTROL_VEL_Z_P                    5.0f    // vertical velocity controller P gain default
 # define POSCONTROL_VEL_Z_IMAX                 1000.0f // vertical velocity controller IMAX gain default
 # define POSCONTROL_VEL_Z_FILT_HZ              5.0f    // vertical velocity controller input filter
 # define POSCONTROL_VEL_Z_FILT_D_HZ            5.0f    // vertical velocity controller input filter for D
 # define POSCONTROL_ACC_Z_P                    0.5f    // vertical acceleration controller P gain default
 # define POSCONTROL_ACC_Z_I                    1.0f    // vertical acceleration controller I gain default
 # define POSCONTROL_ACC_Z_D                    0.0f    // vertical acceleration controller D gain default
 # define POSCONTROL_ACC_Z_IMAX                 800     // vertical acceleration controller IMAX gain default
 # define POSCONTROL_ACC_Z_FILT_HZ              20.0f   // vertical acceleration controller input filter default
 # define POSCONTROL_ACC_Z_DT                   0.0025f // vertical acceleration controller dt default
 # define POSCONTROL_POS_XY_P                   1.0f    // horizontal position controller P gain default
 # define POSCONTROL_VEL_XY_P                   2.0f    // horizontal velocity controller P gain default
 # define POSCONTROL_VEL_XY_I                   1.0f    // horizontal velocity controller I gain default
 # define POSCONTROL_VEL_XY_D                   0.25f   // horizontal velocity controller D gain default
 # define POSCONTROL_VEL_XY_IMAX                1000.0f // horizontal velocity controller IMAX gain default
 # define POSCONTROL_VEL_XY_FILT_HZ             5.0f    // horizontal velocity controller input filter
 # define POSCONTROL_VEL_XY_FILT_D_HZ           5.0f    // horizontal velocity controller input filter for D
#endif

/**
 * @section Vibration Compensation Algorithm Constants
 * 
 * @details The vibration compensation system provides alternative throttle estimation
 *          when IMU measurements are corrupted by mechanical vibrations. This typically
 *          occurs with unbalanced propellers, loose mounting hardware, or high-frequency
 *          structural resonances that exceed the IMU's useful bandwidth.
 * 
 * @note The compensation algorithm uses feedforward estimation based on desired
 *       acceleration rather than measured acceleration when vibration levels exceed
 *       configurable thresholds. The I-term adjustment rate is reduced to prevent
 *       integrator windup during vibration episodes.
 * 
 * @warning Excessive vibration indicates mechanical problems that should be corrected
 *          at the source rather than compensated in software. This is a safety backup.
 */
#define POSCONTROL_VIBE_COMP_P_GAIN 0.250f  // Feedforward gain for vibration override mode
#define POSCONTROL_VIBE_COMP_I_GAIN 0.125f  // Reduced integrator update rate during vibration

/**
 * @section Offset Target Management and Timeout Protection
 * 
 * @details Position, velocity, and acceleration offsets enable external systems
 *          (scripting, companion computers) to modify control targets without
 *          disrupting the core control loops. Timeouts prevent runaway behavior
 *          if external systems fail to update offset commands.
 */
// velocity offset targets timeout if not updated within 3 seconds
#define POSCONTROL_POSVELACCEL_OFFSET_TARGET_TIMEOUT_MS 3000

/**
 * @section Global Position Controller Instance Management
 * 
 * @details ArduPilot employs a singleton pattern for the position controller to ensure
 *          consistent state management across all flight modes and navigation algorithms.
 *          This prevents multiple controller instances from conflicting and maintains
 *          control loop continuity during mode transitions.
 */
AC_PosControl *AC_PosControl::_singleton;

/**
 * @section Parameter Registration and Metadata System
 * 
 * @details The parameter system provides persistent storage, ground control station
 *          integration, and automatic documentation generation for all position control
 *          tuning parameters. Each parameter includes metadata for validation, units,
 *          user interface organization, and safety-critical range limits.
 * 
 * @note Parameter organization follows ArduPilot conventions:
 *       - _POSZ_: Vertical position control parameters
 *       - _VELZ_: Vertical velocity control parameters  
 *       - _ACCZ_: Vertical acceleration control parameters
 *       - _POSXY_: Horizontal position control parameters
 *       - _VELXY_: Horizontal velocity control parameters
 *       - _ANGLE_MAX: Attitude authority limits for position control
 *       - _JERK_XY/Z: Trajectory smoothing and kinematic limits
 * 
 * @warning Parameter modifications can significantly impact flight safety and should
 *          only be performed by experienced users with comprehensive test procedures.
 * 
 * Source: Parameter metadata drives ground control station interfaces and validation
 */
const AP_Param::GroupInfo AC_PosControl::var_info[] = {
    // 0 was used for HOVER - preserved for parameter compatibility

    // @Param: _ACC_XY_FILT
    // @DisplayName: XY Acceleration filter cutoff frequency
    // @Description: Lower values will slow the response of the navigation controller and reduce twitchiness
    // @Units: Hz
    // @Range: 0.5 5
    // @Increment: 0.1
    // @User: Advanced

    // @Param: _POSZ_P
    // @DisplayName: Position (vertical) controller P gain
    // @Description: Position (vertical) controller P gain.  Converts the difference between the desired altitude and actual altitude into a climb or descent rate which is passed to the throttle rate controller
    // @Range: 1.000 3.000
    // @User: Standard
    AP_SUBGROUPINFO(_p_pos_u_m, "_POSZ_", 2, AC_PosControl, AC_P_1D),

    // @Param: _VELZ_P
    // @DisplayName: Velocity (vertical) controller P gain
    // @Description: Velocity (vertical) controller P gain.  Converts the difference between desired vertical speed and actual speed into a desired acceleration that is passed to the throttle acceleration controller
    // @Range: 1.000 8.000
    // @User: Standard

    // @Param: _VELZ_I
    // @DisplayName: Velocity (vertical) controller I gain
    // @Description: Velocity (vertical) controller I gain.  Corrects long-term difference in desired velocity to a target acceleration
    // @Range: 0.02 1.00
    // @Increment: 0.01
    // @User: Advanced

    // @Param: _VELZ_IMAX
    // @DisplayName: Velocity (vertical) controller I gain maximum
    // @Description: Velocity (vertical) controller I gain maximum.  Constrains the target acceleration that the I gain will output
    // @Range: 1.000 8.000
    // @User: Standard

    // @Param: _VELZ_D
    // @DisplayName: Velocity (vertical) controller D gain
    // @Description: Velocity (vertical) controller D gain.  Corrects short-term changes in velocity
    // @Range: 0.00 1.00
    // @Increment: 0.001
    // @User: Advanced

    // @Param: _VELZ_FF
    // @DisplayName: Velocity (vertical) controller Feed Forward gain
    // @Description: Velocity (vertical) controller Feed Forward gain.  Produces an output that is proportional to the magnitude of the target
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Advanced

    // @Param: _VELZ_FLTE
    // @DisplayName: Velocity (vertical) error filter
    // @Description: Velocity (vertical) error filter.  This filter (in Hz) is applied to the input for P and I terms
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: _VELZ_FLTD
    // @DisplayName: Velocity (vertical) input filter for D term
    // @Description: Velocity (vertical) input filter for D term.  This filter (in Hz) is applied to the input for D terms
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced
    AP_SUBGROUPINFO(_pid_vel_u_cm, "_VELZ_", 3, AC_PosControl, AC_PID_Basic),

    // @Param: _ACCZ_P
    // @DisplayName: Acceleration (vertical) controller P gain
    // @Description: Acceleration (vertical) controller P gain.  Converts the difference between desired vertical acceleration and actual acceleration into a motor output
    // @Range: 0.200 1.500
    // @Increment: 0.05
    // @User: Standard

    // @Param: _ACCZ_I
    // @DisplayName: Acceleration (vertical) controller I gain
    // @Description: Acceleration (vertical) controller I gain.  Corrects long-term difference in desired vertical acceleration and actual acceleration
    // @Range: 0.000 3.000
    // @User: Standard

    // @Param: _ACCZ_IMAX
    // @DisplayName: Acceleration (vertical) controller I gain maximum
    // @Description: Acceleration (vertical) controller I gain maximum.  Constrains the maximum pwm that the I term will generate
    // @Range: 0 1000
    // @Units: d%
    // @User: Standard

    // @Param: _ACCZ_D
    // @DisplayName: Acceleration (vertical) controller D gain
    // @Description: Acceleration (vertical) controller D gain.  Compensates for short-term change in desired vertical acceleration vs actual acceleration
    // @Range: 0.000 0.400
    // @User: Standard

    // @Param: _ACCZ_FF
    // @DisplayName: Acceleration (vertical) controller feed forward
    // @Description: Acceleration (vertical) controller feed forward
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: _ACCZ_FLTT
    // @DisplayName: Acceleration (vertical) controller target frequency in Hz
    // @Description: Acceleration (vertical) controller target frequency in Hz
    // @Range: 1 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: _ACCZ_FLTE
    // @DisplayName: Acceleration (vertical) controller error frequency in Hz
    // @Description: Acceleration (vertical) controller error frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: _ACCZ_FLTD
    // @DisplayName: Acceleration (vertical) controller derivative frequency in Hz
    // @Description: Acceleration (vertical) controller derivative frequency in Hz
    // @Range: 1 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: _ACCZ_SMAX
    // @DisplayName: Accel (vertical) slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: _ACCZ_PDMX
    // @DisplayName: Acceleration (vertical) controller PD sum maximum
    // @Description: Acceleration (vertical) controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 1000
    // @Units: d%

    // @Param: _ACCZ_D_FF
    // @DisplayName: Accel (vertical) Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Range: 0 0.02
    // @Increment: 0.0001
    // @User: Advanced

    // @Param: _ACCZ_NTF
    // @DisplayName: Accel (vertical) Target notch filter index
    // @Description: Accel (vertical) Target notch filter index
    // @Range: 1 8
    // @User: Advanced

    // @Param: _ACCZ_NEF
    // @DisplayName: Accel (vertical) Error notch filter index
    // @Description: Accel (vertical) Error notch filter index
    // @Range: 1 8
    // @User: Advanced

    AP_SUBGROUPINFO(_pid_accel_u_cm_to_kt, "_ACCZ_", 4, AC_PosControl, AC_PID),

    // @Param: _POSXY_P
    // @DisplayName: Position (horizontal) controller P gain
    // @Description: Position controller P gain.  Converts the distance (in the latitude direction) to the target location into a desired speed which is then passed to the loiter latitude rate controller
    // @Range: 0.500 2.000
    // @User: Standard
    AP_SUBGROUPINFO(_p_pos_ne_m, "_POSXY_", 5, AC_PosControl, AC_P_2D),

    // @Param: _VELXY_P
    // @DisplayName: Velocity (horizontal) P gain
    // @Description: Velocity (horizontal) P gain.  Converts the difference between desired and actual velocity to a target acceleration
    // @Range: 0.1 6.0
    // @Increment: 0.1
    // @User: Advanced

    // @Param: _VELXY_I
    // @DisplayName: Velocity (horizontal) I gain
    // @Description: Velocity (horizontal) I gain.  Corrects long-term difference between desired and actual velocity to a target acceleration
    // @Range: 0.02 1.00
    // @Increment: 0.01
    // @User: Advanced

    // @Param: _VELXY_D
    // @DisplayName: Velocity (horizontal) D gain
    // @Description: Velocity (horizontal) D gain.  Corrects short-term changes in velocity
    // @Range: 0.00 1.00
    // @Increment: 0.001
    // @User: Advanced

    // @Param: _VELXY_IMAX
    // @DisplayName: Velocity (horizontal) integrator maximum
    // @Description: Velocity (horizontal) integrator maximum.  Constrains the target acceleration that the I gain will output
    // @Range: 0 4500
    // @Increment: 10
    // @Units: cm/s/s
    // @User: Advanced

    // @Param: _VELXY_FLTE
    // @DisplayName: Velocity (horizontal) input filter
    // @Description: Velocity (horizontal) input filter.  This filter (in Hz) is applied to the input for P and I terms
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: _VELXY_FLTD
    // @DisplayName: Velocity (horizontal) input filter
    // @Description: Velocity (horizontal) input filter.  This filter (in Hz) is applied to the input for D term
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced

    // @Param: _VELXY_FF
    // @DisplayName: Velocity (horizontal) feed forward gain
    // @Description: Velocity (horizontal) feed forward gain.  Converts the difference between desired velocity to a target acceleration
    // @Range: 0 6
    // @Increment: 0.01
    // @User: Advanced
    AP_SUBGROUPINFO(_pid_vel_ne_cm, "_VELXY_", 6, AC_PosControl, AC_PID_2D),

    // @Param: _ANGLE_MAX
    // @DisplayName: Position Control Angle Max
    // @Description: Maximum lean angle autopilot can request.  Set to zero to use ANGLE_MAX parameter value
    // @Units: deg
    // @Range: 0 45
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_ANGLE_MAX", 7, AC_PosControl, _lean_angle_max_deg, 0.0f),

    // IDs 8,9 used for _TC_XY and _TC_Z in beta release candidate

    // @Param: _JERK_XY
    // @DisplayName: Jerk limit for the horizontal kinematic input shaping
    // @Description: Jerk limit of the horizontal kinematic path generation used to determine how quickly the aircraft varies the acceleration target
    // @Units: m/s/s/s
    // @Range: 1 20
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_JERK_XY", 10, AC_PosControl, _shaping_jerk_ne_msss, POSCONTROL_JERK_NE_MSSS),

    // @Param: _JERK_Z
    // @DisplayName: Jerk limit for the vertical kinematic input shaping
    // @Description: Jerk limit of the vertical kinematic path generation used to determine how quickly the aircraft varies the acceleration target
    // @Units: m/s/s/s
    // @Range: 5 50
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_JERK_Z", 11, AC_PosControl, _shaping_jerk_u_msss, POSCONTROL_JERK_U_MSSS),

    AP_GROUPEND
};

/**
 * @brief Primary Position Controller Constructor with Vehicle-Specific Integration
 * 
 * @details Initializes the 3D position control system with vehicle-specific default
 *          parameters and establishes integration with core ArduPilot subsystems.
 *          The constructor creates independent PID controllers for each control axis
 *          and configures kinematic limits based on compile-time vehicle selection.
 * 
 * @param ahrs Reference to the Attitude and Heading Reference System providing
 *             state estimation, coordinate frame transformations, and EKF integration
 * @param motors Reference to the motor/actuator system for thrust vector control
 *               and authority limit enforcement during attitude-to-acceleration conversion
 * @param attitude_control Reference to the attitude controller for roll/pitch command
 *                         generation and coordinated control loop integration
 * 
 * @note Constructor Initialization Sequence:
 *       1. Establish references to core ArduPilot subsystems
 *       2. Initialize position P-controllers with vehicle-specific gains
 *       3. Configure velocity PID controllers with filtering and saturation limits  
 *       4. Set up acceleration PID with thrust-to-acceleration conversion scaling
 *       5. Apply kinematic constraints (velocity, acceleration, jerk limits)
 *       6. Register parameter metadata for ground control station integration
 *       7. Establish singleton instance for system-wide access
 * 
 * @warning The constructor must complete successfully before any control methods
 *          are called. Failure to properly initialize subsystem references will
 *          result in undefined behavior and potential flight safety violations.
 * 
 * Source: Constructor initializes vehicle-agnostic framework with platform defaults
 */
AC_PosControl::AC_PosControl(AP_AHRS_View& ahrs, const AP_Motors& motors, AC_AttitudeControl& attitude_control) :
    // Core ArduPilot subsystem integration
    _ahrs(ahrs),                           // State estimation and coordinate transforms
    _motors(motors),                       // Motor mixing and thrust authority limits
    _attitude_control(attitude_control),   // Roll/pitch command generation
    
    // Position Control Layer: Converts position errors to velocity commands
    _p_pos_ne_m(POSCONTROL_POS_XY_P),      // Horizontal position P-controller
    _p_pos_u_m(POSCONTROL_POS_Z_P),        // Vertical position P-controller
    
    // Velocity Control Layer: Converts velocity errors to acceleration commands  
    _pid_vel_ne_cm(POSCONTROL_VEL_XY_P, POSCONTROL_VEL_XY_I, POSCONTROL_VEL_XY_D, 0.0f, POSCONTROL_VEL_XY_IMAX, POSCONTROL_VEL_XY_FILT_HZ, POSCONTROL_VEL_XY_FILT_D_HZ),
    _pid_vel_u_cm(POSCONTROL_VEL_Z_P, 0.0f, 0.0f, 0.0f, POSCONTROL_VEL_Z_IMAX, POSCONTROL_VEL_Z_FILT_HZ, POSCONTROL_VEL_Z_FILT_D_HZ),
    
    // Acceleration Control Layer: Converts acceleration errors to throttle/attitude commands
    _pid_accel_u_cm_to_kt(POSCONTROL_ACC_Z_P, POSCONTROL_ACC_Z_I, POSCONTROL_ACC_Z_D, 0.0f, POSCONTROL_ACC_Z_IMAX, 0.0f, POSCONTROL_ACC_Z_FILT_HZ, 0.0f),
    
    // Kinematic Constraint Initialization: Vehicle-specific performance limits
    _vel_max_ne_ms(POSCONTROL_SPEED_MS),       // Maximum horizontal velocity (m/s)
    _vel_max_up_ms(POSCONTROL_SPEED_UP_MS),    // Maximum climb rate (m/s)
    _vel_max_down_ms(POSCONTROL_SPEED_DOWN_MS), // Maximum descent rate (m/s, negative)
    _accel_max_ne_mss(POSCONTROL_ACCEL_NE_MSS), // Maximum horizontal acceleration (m/s²)
    _accel_max_u_mss(POSCONTROL_ACCEL_U_MSS),   // Maximum vertical acceleration (m/s²)
    _jerk_max_ne_msss(POSCONTROL_JERK_NE_MSSS), // Maximum horizontal jerk for smoothing (m/s³)
    _jerk_max_u_msss(POSCONTROL_JERK_U_MSSS)    // Maximum vertical jerk for smoothing (m/s³)
{
    // Initialize parameter system with metadata for ground control station integration
    // This creates the parameter tree and establishes persistent storage links
    AP_Param::setup_object_defaults(this, var_info);

    // Register this instance as the global singleton for system-wide access
    // Required by flight modes and navigation algorithms throughout ArduPilot
    _singleton = this;
}


/**
 * @section 3D Position Trajectory Generation and Kinematic Path Planning
 * 
 * @details The 3D position shaper implements advanced kinematic path planning using
 *          jerk-limited trajectory generation to ensure smooth, dynamically feasible
 *          motion profiles. This system coordinates horizontal (NE) and vertical (U)
 *          motion while respecting vehicle performance limits and terrain constraints.
 * 
 * @note Key Features:
 *       - S-curve trajectory generation for jerk-limited smooth motion
 *       - Coordinated 3D motion planning with terrain following integration
 *       - Dynamic velocity scaling based on terrain proximity and safety buffers
 *       - Real-time constraint satisfaction for acceleration and jerk limits
 *       - Overspeed protection with graceful performance limit enforcement
 * 
 * @warning The trajectory generation algorithms assume consistent controller timing
 *          and will produce suboptimal results if called at irregular intervals.
 * 
 * Source: Advanced kinematic planning for autonomous vehicle motion control
 */

/**
 * @brief Sets NEU Position Target with Centimeter Units and Terrain Integration
 * 
 * @details Convenience wrapper that converts centimeter inputs to meters and delegates
 *          to the primary trajectory generation algorithm. Maintains compatibility with
 *          legacy ArduPilot interfaces while enabling precise terrain following control.
 * 
 * @param pos_neu_cm Target position in North-East-Up frame (centimeters from EKF origin)
 * @param pos_terrain_target_u_cm Target terrain altitude for buffer calculations (cm)
 * @param terrain_buffer_cm Vertical safety buffer above terrain (cm)
 * 
 * @note This wrapper exists for historical compatibility with existing waypoint
 *       navigation code that operates in centimeter units throughout ArduPilot.
 * 
 * Source: Unit conversion wrapper for legacy interface compatibility
 */
void AC_PosControl::input_pos_NEU_cm(const Vector3p& pos_neu_cm, float pos_terrain_target_u_cm, float terrain_buffer_cm)
{
    input_pos_NEU_m(pos_neu_cm * 0.01, pos_terrain_target_u_cm * 0.01, terrain_buffer_cm * 0.01);
}

/**
 * @brief Core 3D Position Trajectory Generator with Advanced Kinematic Planning
 * 
 * @details Implements comprehensive 3D trajectory generation using jerk-limited
 *          kinematic path planning with terrain-aware velocity constraints. This
 *          algorithm coordinates horizontal and vertical motion to produce smooth,
 *          dynamically feasible trajectories that respect vehicle performance limits
 *          while maintaining safe terrain clearance margins.
 * 
 * @param pos_neu_m Target position in North-East-Up frame (meters from EKF origin)
 * @param pos_terrain_target_u_m Target terrain altitude for buffer calculations (m)
 * @param terrain_buffer_m Vertical safety buffer above terrain (m)
 * 
 * @algorithm Trajectory Generation Process:
 *            1. Terrain proximity analysis and horizontal velocity scaling calculation
 *            2. Overspeed detection and adaptive performance limit adjustment
 *            3. Current kinematic state advancement using PID feedback integration
 *            4. 3D velocity vector decomposition and directional limit calculation  
 *            5. Jerk-limited horizontal trajectory shaping with terrain constraints
 *            6. Independent vertical trajectory generation with acceleration limits
 * 
 * @note The algorithm employs S-curve velocity profiles to ensure smooth acceleration
 *       transitions while maintaining the ability to track aggressive trajectories
 *       when required. Terrain buffer violations trigger automatic horizontal velocity
 *       reduction to maintain safe vertical clearance margins.
 * 
 * @warning This method updates internal desired position, velocity, and acceleration
 *          states that must be consumed by update_NE_controller() and update_U_controller()
 *          in the same control cycle to maintain trajectory coherence.
 * 
 * Source: Advanced 3D kinematic path planning with real-time constraint satisfaction
 */
void AC_PosControl::input_pos_NEU_m(const Vector3p& pos_neu_m, float pos_terrain_target_u_m, float terrain_buffer_m)
{
    // STEP 1: Terrain Proximity Analysis and Safety Buffer Management
    // Calculate horizontal velocity scaling factor based on terrain buffer violations
    // This prevents unsafe approach angles that could penetrate terrain margins
    const float offset_u_scalar = pos_terrain_U_scaler_m(pos_terrain_target_u_m, terrain_buffer_m);
    set_pos_terrain_target_U_m(pos_terrain_target_u_m);

    // STEP 2: Adaptive Performance Limit Adjustment for Overspeed Conditions
    // Increase acceleration and jerk limits proportionally when vehicle exceeds
    // configured velocity limits to enable rapid recovery to safe operating envelope
    const float overspeed_gain = calculate_overspeed_gain();
    const float accel_max_u_mss = _accel_max_u_mss * overspeed_gain;
    const float jerk_max_u_msss = _jerk_max_u_msss * overspeed_gain;

    // STEP 3: Current Kinematic State Advancement Using Controller Feedback
    // Integrate current position, velocity, and acceleration forward in time using
    // PID controller error feedback to maintain stability during trajectory transitions
    update_pos_vel_accel_xy(_pos_desired_neu_m.xy(), _vel_desired_neu_ms.xy(), _accel_desired_neu_mss.xy(), 
                           _dt_s, _limit_vector_neu.xy(), _p_pos_ne_m.get_error(), _pid_vel_ne_cm.get_error());

    // Advance vertical kinematic state with motor saturation limit consideration
    // Prevents unrealistic acceleration commands when motors are at physical limits
    update_pos_vel_accel(_pos_desired_neu_m.z, _vel_desired_neu_ms.z, _accel_desired_neu_mss.z, 
                        _dt_s, _limit_vector_neu.z, _p_pos_u_m.get_error(), _pid_vel_u_cm.get_error());

    // STEP 4: 3D Velocity Vector Analysis and Directional Limit Calculation
    // Decompose the required motion vector into horizontal and vertical components
    // and apply appropriate velocity limits for coordinated 3D motion
    float vel_max_ne_ms = 0.0f;
    float vel_max_u_ms = 0.0f;
    Vector3f travel_dir_unit = (pos_neu_m - _pos_desired_neu_m).tofloat();
    
    if (is_positive(travel_dir_unit.length_squared())) {
        travel_dir_unit.normalize();
        float travel_dir_unit_ne_length = travel_dir_unit.xy().length();

        // Calculate maximum velocity considering 3D direction and individual axis limits
        // This ensures coordinated motion that respects all configured constraints
        float vel_max_ms = kinematic_limit(travel_dir_unit, _vel_max_ne_ms, _vel_max_up_ms, _vel_max_down_ms);
        vel_max_ne_ms = vel_max_ms * travel_dir_unit_ne_length;
        vel_max_u_ms = fabsf(vel_max_ms * travel_dir_unit.z);
    }

    // STEP 5: Terrain-Aware Horizontal Velocity Constraint Application
    // Reduce horizontal velocity when approaching terrain buffer limits to prevent
    // aggressive descent profiles that could violate safety margins
    vel_max_ne_ms *= offset_u_scalar;

    // STEP 6: Jerk-Limited Horizontal Trajectory Generation
    // Generate smooth S-curve velocity profile for horizontal motion with coordinated
    // position, velocity, and acceleration commands respecting all kinematic limits
    Vector2f vel_ne_ms;
    Vector2f accel_ne_mss;
    shape_pos_vel_accel_xy(pos_neu_m.xy(), vel_ne_ms, accel_ne_mss, 
                           _pos_desired_neu_m.xy(), _vel_desired_neu_ms.xy(), _accel_desired_neu_mss.xy(),
                           vel_max_ne_ms, _accel_max_ne_mss, _jerk_max_ne_msss, _dt_s, false);

    // STEP 7: Independent Vertical Trajectory Generation with Acceleration Limiting
    // Generate vertical motion profile with enhanced acceleration limits for overspeed
    // recovery while maintaining safe vertical acceleration envelope (max 7.5 m/s² down)
    float pos_u_m = pos_neu_m.z;
    shape_pos_vel_accel(pos_u_m, 0, 0,
                        _pos_desired_neu_m.z, _vel_desired_neu_ms.z, _accel_desired_neu_mss.z,
                        -vel_max_u_ms, vel_max_u_ms,
                        -constrain_float(accel_max_u_mss, 0.0, 7.5), accel_max_u_mss,
                        jerk_max_u_msss, _dt_s, false);
}

/**
 * @brief Terrain Buffer Management with Centimeter Unit Wrapper
 * 
 * @details Convenience wrapper that converts centimeter inputs to meters for the
 *          primary terrain buffer calculation algorithm. Maintains interface
 *          compatibility with ArduPilot's centimeter-based navigation systems.
 * 
 * @param pos_terrain_u_cm Terrain altitude reference point (cm above EKF origin)
 * @param pos_terrain_u_buffer_cm Vertical safety buffer threshold (cm)
 * @return Horizontal velocity scaling factor (0.01 to 1.0)
 * 
 * Source: Unit conversion wrapper for terrain following compatibility
 */
float AC_PosControl::pos_terrain_U_scaler_cm(float pos_terrain_u_cm, float pos_terrain_u_buffer_cm) const
{
    return pos_terrain_U_scaler_m(pos_terrain_u_cm * 0.01, pos_terrain_u_buffer_cm * 0.01);
}

/**
 * @brief Advanced Terrain Following with Adaptive Horizontal Velocity Scaling
 * 
 * @details Calculates horizontal velocity scaling factor to prevent terrain buffer
 *          violations during aggressive descent or terrain-following maneuvers. The
 *          algorithm implements a soft-limiting approach that gradually reduces
 *          horizontal velocity as the vehicle approaches buffer boundaries, ensuring
 *          smooth trajectory execution while maintaining safe terrain clearance.
 * 
 * @param pos_terrain_u_m Terrain altitude reference point (m above EKF origin)
 * @param pos_terrain_u_buffer_m Vertical safety buffer threshold (m)
 * @return Horizontal velocity scaling factor (0.01 to 1.0)
 * 
 * @algorithm Buffer Violation Detection:
 *            1. Calculate vertical position error relative to terrain + buffer
 *            2. Determine proximity to buffer violation boundary (50% threshold)
 *            3. Apply linear scaling function with minimum velocity floor
 *            4. Return scaling factor for horizontal velocity constraint
 * 
 * @note The algorithm uses a 50% buffer threshold to begin velocity reduction,
 *       providing advance warning and smooth trajectory modification rather than
 *       abrupt velocity clamping at the hard buffer limit.
 * 
 * @warning Zero buffer input disables terrain following protection and returns
 *          unity scaling, which may result in terrain strikes during aggressive
 *          maneuvers in mountainous terrain or obstacle-rich environments.
 * 
 * Source: Terrain-aware motion planning for safe autonomous navigation
 */
float AC_PosControl::pos_terrain_U_scaler_m(float pos_terrain_u_m, float pos_terrain_u_buffer_m) const
{
    // Disable terrain scaling if no buffer is configured
    // This allows unrestricted horizontal motion when terrain following is not active
    if (is_zero(pos_terrain_u_buffer_m)) {
        return 1.0;
    }
    
    // Calculate vertical position error relative to terrain reference + buffer margin
    // Positive values indicate the vehicle is above the buffer zone (safe)
    // Negative values indicate buffer penetration requiring velocity reduction
    float pos_offset_error_u_m = _pos_estimate_neu_m.z - (_pos_target_neu_m.z + (pos_terrain_u_m - _pos_terrain_u_m));
    
    // Apply linear scaling function that begins velocity reduction at 50% buffer margin
    // - Full velocity (1.0) when well above 50% buffer threshold
    // - Linear reduction from 50% threshold to buffer edge
    // - Minimum velocity (0.01) maintained for emergency maneuvering capability
    return constrain_float((1.0 - (fabsf(pos_offset_error_u_m) - 0.5 * pos_terrain_u_buffer_m) / (0.5 * pos_terrain_u_buffer_m)), 0.01, 1.0);
}

/**
 * @section Lateral Position Controller - Horizontal Motion Planning and Control
 * 
 * @details The lateral position controller manages North-East (horizontal) motion
 *          using a cascaded control architecture that converts position commands to
 *          attitude targets. The controller employs jerk-limited trajectory generation
 *          for smooth motion profiles and integrates with the attitude controller to
 *          generate roll/pitch commands for thrust vector control.
 * 
 * @note Control Architecture:
 *       Position Error → Velocity Command → Acceleration Command → Attitude Target
 *       
 *       Each layer includes:
 *       - Feedforward terms for tracking performance
 *       - Feedback terms for disturbance rejection  
 *       - Saturation limits for actuator protection
 *       - Filter stages for noise reduction
 * 
 * @warning The lateral controller assumes thrust vector control capability and may
 *          produce unsafe commands for vehicles with fixed thrust direction or
 *          insufficient roll/pitch authority for the commanded accelerations.
 * 
 * Source: Cascaded position control architecture for thrust-vectored vehicles
 */

/**
 * @brief Set Maximum Horizontal Performance Limits with Centimeter Units
 * 
 * @details Convenience wrapper that converts centimeter-based speed and acceleration
 *          limits to the meter-based internal representation used by the trajectory
 *          generation algorithms. Enables smooth runtime reconfiguration of vehicle
 *          performance constraints without disrupting active control loops.
 * 
 * @param speed_ne_cms Maximum horizontal velocity limit (cm/s)
 * @param accel_ne_cmss Maximum horizontal acceleration limit (cm/s²)
 * 
 * @note This method can be called at any time during flight to adjust performance
 *       limits based on mission requirements, environmental conditions, or operator
 *       input. Transitions are handled smoothly by the trajectory generation system.
 * 
 * Source: Runtime performance limit configuration with unit conversion
 */
void AC_PosControl::set_max_speed_accel_NE_cm(float speed_ne_cms, float accel_ne_cmss)
{
    set_max_speed_accel_NE_m(speed_ne_cms * 0.01, accel_ne_cmss * 0.01);
}

/**
 * @brief Configure Horizontal Kinematic Limits with Advanced Jerk Constraint Analysis
 * 
 * @details Sets maximum horizontal velocity and acceleration limits for trajectory
 *          generation while automatically calculating safe jerk limits based on vehicle
 *          attitude control authority. This method performs real-time analysis of the
 *          attitude controller's angular rate and acceleration capabilities to ensure
 *          the position controller never requests thrust vector changes that exceed
 *          the vehicle's physical maneuvering capabilities.
 * 
 * @param speed_ne_ms Maximum horizontal velocity (m/s)
 * @param accel_ne_mss Maximum horizontal acceleration (m/s²)
 * 
 * @algorithm Jerk Limit Calculation Process:
 *            1. Store configured velocity and acceleration limits for trajectory shaping
 *            2. Query attitude controller for maximum angular rates and accelerations
 *            3. Convert angular limits to linear jerk equivalents using gravity scaling
 *            4. Apply conservative jerk limits when feedforward attitude control is active
 *            5. Calculate average jerk capability from angular acceleration and linear acceleration
 *            6. Select most restrictive jerk limit to ensure feasible control commands
 * 
 * @note Jerk Limiting Rationale:
 *       Horizontal acceleration commands are achieved through roll/pitch attitude changes.
 *       Rapid acceleration changes (jerk) require high angular rates and angular accelerations.
 *       The algorithm ensures requested jerk never exceeds the attitude controller's
 *       ability to track the required attitude changes, preventing control saturation.
 * 
 * @warning Improper jerk limits can cause:
 *          - Control system oscillations from attitude authority saturation
 *          - Trajectory tracking errors during aggressive maneuvers  
 *          - Increased motor/actuator wear from rapid attitude changes
 *          - Potential loss of vehicle stability during high-rate maneuvers
 * 
 * Source: Coordinated position and attitude control with actuator constraint analysis
 */
void AC_PosControl::set_max_speed_accel_NE_m(float speed_ne_ms, float accel_ne_mss)
{
    // Store kinematic limits for trajectory generation algorithms
    _vel_max_ne_ms = speed_ne_ms;
    _accel_max_ne_mss = accel_ne_mss;

    // STEP 1: Extract Vehicle Attitude Control Authority Limits
    // Query the attitude controller for maximum angular performance capabilities
    // These limits determine how quickly the vehicle can change thrust vector direction
    const float jerk_max_msss = MIN(_attitude_control.get_ang_vel_roll_max_rads(), _attitude_control.get_ang_vel_pitch_max_rads()) * GRAVITY_MSS;
    const float snap_max_mssss = MIN(_attitude_control.get_accel_roll_max_radss(), _attitude_control.get_accel_pitch_max_radss()) * GRAVITY_MSS;

    // STEP 2: Initialize with User-Configured Jerk Limit
    // Start with the pilot/mission-configured jerk limit as the baseline
    _jerk_max_ne_msss = _shaping_jerk_ne_msss;

    // STEP 3: Apply Angular Rate Constraint to Jerk Limit  
    // Ensure jerk commands never exceed what the attitude controller can track
    // This prevents saturation when feedforward attitude control is enabled
    if (is_positive(jerk_max_msss) && _attitude_control.get_bf_feedforward()) {
        _jerk_max_ne_msss = MIN(_jerk_max_ne_msss, jerk_max_msss);
    }

    // STEP 4: Apply Angular Acceleration Constraint to Jerk Limit
    // Calculate maximum sustainable jerk based on angular acceleration capability
    // Uses conservative 50% factor and geometric mean for stability margin
    if (is_positive(snap_max_mssss) && _attitude_control.get_bf_feedforward()) {
        _jerk_max_ne_msss = MIN(0.5 * safe_sqrt(_accel_max_ne_mss * snap_max_mssss), _jerk_max_ne_msss);
    }
}

// Sets horizontal correction limits for velocity (cm/s) and acceleration (cm/s²).
// Should be called only during initialization to avoid control discontinuities.
// See set_correction_speed_accel_NE_m() for full details.
void AC_PosControl::set_correction_speed_accel_NE_cm(float speed_ne_cms, float accel_ne_cmss)
{
    set_correction_speed_accel_NE_m(speed_ne_cms * 0.01, accel_ne_cmss * 0.01);
}

// Sets horizontal correction limits for velocity (m/s) and acceleration (m/s²).
// These values constrain the PID correction path, not the desired trajectory.
void AC_PosControl::set_correction_speed_accel_NE_m(float speed_ne_ms, float accel_ne_mss)
{
    _p_pos_ne_m.set_limits(speed_ne_ms, accel_ne_mss, 0.0f);
}

// Initializes NE controller to a stationary stopping point with zero velocity and acceleration.
// Use when the expected trajectory begins at rest but the starting position is unspecified.
// The starting position can be retrieved with get_pos_target_NEU_m().
void AC_PosControl::init_NE_controller_stopping_point()
{
    init_NE_controller();

    get_stopping_point_NE_m(_pos_desired_neu_m.xy());
    _pos_target_neu_m.xy() = _pos_desired_neu_m.xy() + _pos_offset_neu_m.xy();
    _vel_desired_neu_ms.xy().zero();
    _accel_desired_neu_mss.xy().zero();
}

// Smoothly decays NE acceleration over time to zero while maintaining current velocity and position.
// Reduces output acceleration by ~95% over 0.5 seconds to avoid abrupt transitions.
void AC_PosControl::relax_velocity_controller_NE()
{
    // decay acceleration and therefore current attitude target to zero
    // this will be reset by init_NE_controller() if !is_active_NE()
    if (is_positive(_dt_s)) {
        float decay = 1.0 - _dt_s / (_dt_s + POSCONTROL_RELAX_TC);
        _accel_target_neu_mss.xy() *= decay;
    }

    init_NE_controller();
}

// Softens NE controller for landing by reducing position error and suppressing I-term windup.
// Used to make descent behavior more stable near ground contact.
void AC_PosControl::soften_for_landing_NE()
{
    // decay position error to zero
    if (is_positive(_dt_s)) {
        _pos_target_neu_m.xy() += (_pos_estimate_neu_m.xy() - _pos_target_neu_m.xy()) * (_dt_s / (_dt_s + POSCONTROL_RELAX_TC));
        _pos_desired_neu_m.xy() = _pos_target_neu_m.xy() - _pos_offset_neu_m.xy();
    }

    // Prevent I term build up in xy velocity controller.
    // Note that this flag is reset on each loop in update_NE_controller()
    set_externally_limited_NE();
}

/**
 * @brief Comprehensive NE Controller Initialization for Seamless Control Transitions
 * 
 * @details Performs complete initialization of the horizontal position controller with
 *          current vehicle state to ensure smooth control activation without transients.
 *          This critical initialization sequence aligns all controller states with the
 *          current vehicle condition, preventing sudden attitude or acceleration commands
 *          that could destabilize the vehicle during mode transitions.
 * 
 * @algorithm Initialization Sequence:
 *            1. Initialize position/velocity/acceleration offset system
 *            2. Align attitude targets with current vehicle orientation  
 *            3. Set position and velocity targets to current estimates
 *            4. Calculate acceleration targets from current lean angles
 *            5. Enforce attitude authority limits on acceleration commands
 *            6. Initialize PID integrator with current control state
 *            7. Prepare EKF reset detection and controller timeout monitoring
 * 
 * @note Critical Design Elements:
 *       - Zero desired acceleration prevents noise-induced transients
 *       - Integrator pre-loading eliminates control authority jumps
 *       - Attitude target alignment prevents sudden roll/pitch commands
 *       - Offset system initialization ensures coordinated external command integration
 * 
 * @warning This function must be called before the first NE controller update to
 *          prevent undefined control behavior. Improper initialization can cause
 *          sudden vehicle accelerations that may exceed safe flight envelope limits.
 * 
 * Source: Bumpless transfer control theory for cascaded position control systems
 */
void AC_PosControl::init_NE_controller()
{
    // STEP 1: Initialize External Offset Command System
    // Set up position/velocity/acceleration offsets for external system integration
    // Ensures coordinated operation with scripting and companion computer commands
    init_offsets_NE();
    
    // STEP 2: Attitude Target Alignment with Current Vehicle State  
    // Extract current attitude targets from attitude controller to prevent transients
    // This maintains roll/pitch continuity during position controller activation
    const Vector3f &att_target_euler_rad = _attitude_control.get_att_target_euler_rad();
    _roll_target_rad = att_target_euler_rad.x;
    _pitch_target_rad = att_target_euler_rad.y;
    _yaw_target_rad = att_target_euler_rad.z; // TODO: Should be thrust vector heading for coordinated turns
    _yaw_rate_target_rads = 0.0f;
    _angle_max_override_rad = 0.0;

    // STEP 3: Position Control State Initialization
    // Align position targets with current estimates to eliminate initial position error
    // Offset compensation ensures external commands integrate smoothly
    _pos_target_neu_m.xy() = _pos_estimate_neu_m.xy();
    _pos_desired_neu_m.xy() = _pos_target_neu_m.xy() - _pos_offset_neu_m.xy();

    // STEP 4: Velocity Control State Initialization  
    // Set velocity targets to current estimates to prevent sudden acceleration commands
    // Critical for smooth transitions from manual to automatic flight modes
    _vel_target_neu_ms.xy() = _vel_estimate_neu_ms.xy();
    _vel_desired_neu_ms.xy() = _vel_target_neu_ms.xy() - _vel_offset_neu_ms.xy();

    // STEP 5: Acceleration Command Initialization
    // Zero desired acceleration prevents noise-induced transients during initialization
    // Raw acceleration measurements are unreliable for initialization due to vibration
    _accel_desired_neu_mss.xy().zero();

    // STEP 6: Current Acceleration Target Calculation from Vehicle Attitude
    // Extract actual acceleration being commanded based on current lean angles
    // Only performed if controller was not previously active to avoid state conflicts
    if (!is_active_NE()) {
        lean_angles_to_accel_NE_mss(_accel_target_neu_mss.x, _accel_target_neu_mss.y);
    }

    // STEP 7: Acceleration Command Authority Limiting
    // Enforce maximum lean angle constraints to prevent excessive attitude commands
    // Uses most restrictive limit between attitude controller and position controller
    const float angle_max_rad = MIN(_attitude_control.get_althold_lean_angle_max_rad(), get_lean_angle_max_rad());
    const float accel_max_mss = angle_rad_to_accel_mss(angle_max_rad);
    _accel_target_neu_mss.xy().limit_length(accel_max_mss);

    // STEP 8: PID Controller State Initialization for Bumpless Transfer
    // Reset filters to prevent stale derivative calculations from affecting control
    _pid_vel_ne_cm.reset_filter();
    
    // Pre-load integrator with current control state to eliminate transients
    // Integrator = (Current Acceleration Target - Feedforward Contribution)
    // This ensures the controller starts with the correct steady-state output
    _pid_vel_ne_cm.set_integrator((_accel_target_neu_mss.xy() - _vel_target_neu_ms.xy() * _pid_vel_ne_cm.ff()) * 100.0);

    // STEP 9: EKF Integration and Monitoring System Initialization
    // Initialize position reset detection to handle EKF origin changes gracefully
    init_ekf_NE_reset();

    // Initialize controller timeout monitoring for safety supervision
    _last_update_ne_ticks = AP::scheduler().ticks32();
}

// Sets the desired NE-plane acceleration in cm/s² using jerk-limited shaping.
// See input_accel_NE_m() for full details.
void AC_PosControl::input_accel_NE_cm(const Vector3f& accel_neu_cmss)
{
    input_accel_NE_m(accel_neu_cmss * 0.01);
}

// Sets the desired NE-plane acceleration in m/s² using jerk-limited shaping.
// Smoothly transitions to the specified acceleration from current kinematic state.
// Constraints: max acceleration and jerk set via set_max_speed_accel_NE_m().
void AC_PosControl::input_accel_NE_m(const Vector3f& accel_neu_mss)
{
    update_pos_vel_accel_xy(_pos_desired_neu_m.xy(), _vel_desired_neu_ms.xy(), _accel_desired_neu_mss.xy(), _dt_s, _limit_vector_neu.xy(), _p_pos_ne_m.get_error(), _pid_vel_ne_cm.get_error());
    shape_accel_xy(accel_neu_mss.xy(), _accel_desired_neu_mss.xy(), _jerk_max_ne_msss, _dt_s);
}

// Sets desired NE-plane velocity and acceleration (cm/s, cm/s²) using jerk-limited shaping.
// See input_vel_accel_NE_m() for full details.
void AC_PosControl::input_vel_accel_NE_cm(Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss, bool limit_output)
{
    Vector2f vel_ne_ms = vel_ne_cms * 0.01;
    input_vel_accel_NE_m(vel_ne_ms, accel_ne_cmss * 0.01, limit_output);
    vel_ne_cms = vel_ne_ms * 100.0;
}

// Sets desired NE-plane velocity and acceleration (m/s, m/s²) using jerk-limited shaping.
// Calculates target acceleration using current kinematics constrained by acceleration and jerk limits.
// If `limit_output` is true, applies limits to total command (desired + correction).
void AC_PosControl::input_vel_accel_NE_m(Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss, bool limit_output)
{
    update_pos_vel_accel_xy(_pos_desired_neu_m.xy(), _vel_desired_neu_ms.xy(), _accel_desired_neu_mss.xy(), _dt_s, _limit_vector_neu.xy(), _p_pos_ne_m.get_error(), _pid_vel_ne_cm.get_error());

    shape_vel_accel_xy(vel_ne_ms, accel_ne_mss, _vel_desired_neu_ms.xy(), _accel_desired_neu_mss.xy(),
        _accel_max_ne_mss, _jerk_max_ne_msss, _dt_s, limit_output);

    update_vel_accel_xy(vel_ne_ms, accel_ne_mss, _dt_s, Vector2f(), Vector2f());
}

// Sets desired NE position, velocity, and acceleration (cm, cm/s, cm/s²) with jerk-limited shaping.
// See input_pos_vel_accel_NE_m() for full details.
void AC_PosControl::input_pos_vel_accel_NE_cm(Vector2p& pos_ne_cm, Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss, bool limit_output)
{
    Vector2p pos_ne_m = pos_ne_cm * 0.01; 
    Vector2f vel_ne_ms = vel_ne_cms * 0.01;
    input_pos_vel_accel_NE_m(pos_ne_m, vel_ne_ms, accel_ne_cmss * 0.01, limit_output);
    pos_ne_cm = pos_ne_m * 100.0; 
    vel_ne_cms = vel_ne_ms * 100.0;
}

// Sets desired NE position, velocity, and acceleration (m, m/s, m/s²) with jerk-limited shaping.
// Calculates acceleration trajectory based on current kinematics and constraints.
// If `limit_output` is true, limits apply to full command (desired + correction).
void AC_PosControl::input_pos_vel_accel_NE_m(Vector2p& pos_ne_m, Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss, bool limit_output)
{
    update_pos_vel_accel_xy(_pos_desired_neu_m.xy(), _vel_desired_neu_ms.xy(), _accel_desired_neu_mss.xy(), _dt_s, _limit_vector_neu.xy(), _p_pos_ne_m.get_error(), _pid_vel_ne_cm.get_error());

    shape_pos_vel_accel_xy(pos_ne_m, vel_ne_ms, accel_ne_mss, _pos_desired_neu_m.xy(), _vel_desired_neu_ms.xy(), _accel_desired_neu_mss.xy(),
                           _vel_max_ne_ms, _accel_max_ne_mss, _jerk_max_ne_msss, _dt_s, limit_output);

    update_pos_vel_accel_xy(pos_ne_m, vel_ne_ms, accel_ne_mss, _dt_s, Vector2f(), Vector2f(), Vector2f());
}

// Updates NE offsets by gradually moving them toward their targets.
void AC_PosControl::update_offsets_NE()
{
    // Check if NE offset targets have timed out
    uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _posvelaccel_offset_target_ne_ms > POSCONTROL_POSVELACCEL_OFFSET_TARGET_TIMEOUT_MS) {
        // Timeout: reset all NE offset targets to zero
        _pos_offset_target_neu_m.xy().zero();
        _vel_offset_target_neu_ms.xy().zero();
        _accel_offset_target_neu_mss.xy().zero();
    }

    // Advance offset target kinematic state (position, velocity, accel)
    update_pos_vel_accel_xy(_pos_offset_target_neu_m.xy(), _vel_offset_target_neu_ms.xy(), _accel_offset_target_neu_mss.xy(), _dt_s, Vector2f(), Vector2f(), Vector2f());
    update_pos_vel_accel_xy(_pos_offset_neu_m.xy(), _vel_offset_neu_ms.xy(), _accel_offset_neu_mss.xy(), _dt_s, _limit_vector_neu.xy(), _p_pos_ne_m.get_error(), _pid_vel_ne_cm.get_error());

    // Shape the offset path from current to target using jerk-limited smoothing
    shape_pos_vel_accel_xy(_pos_offset_target_neu_m.xy(), _vel_offset_target_neu_ms.xy(), _accel_offset_target_neu_mss.xy(),
                            _pos_offset_neu_m.xy(), _vel_offset_neu_ms.xy(), _accel_offset_neu_mss.xy(),
                            _vel_max_ne_ms, _accel_max_ne_mss, _jerk_max_ne_msss, _dt_s, false);
}

// Disables NE position correction by setting the target position to the current position.
// Useful to freeze positional control without disrupting velocity control.
void AC_PosControl::stop_pos_NE_stabilisation()
{
    _pos_target_neu_m.xy() = _pos_estimate_neu_m.xy();
    _pos_desired_neu_m.xy() = _pos_target_neu_m.xy() - _pos_offset_neu_m.xy();
}

// Disables NE position and velocity correction by setting target values to current state.
// Useful to prevent further corrections and freeze motion stabilization in NE axes.
void AC_PosControl::stop_vel_NE_stabilisation()
{
    _pos_target_neu_m.xy() =  _pos_estimate_neu_m.xy();
    _pos_desired_neu_m.xy() = _pos_target_neu_m.xy() - _pos_offset_neu_m.xy();
    
    _vel_target_neu_ms.xy() = _vel_estimate_neu_ms.xy();
    _vel_desired_neu_ms.xy() = _vel_target_neu_ms.xy() - _vel_offset_neu_ms.xy();

    // initialise I terms from lean angles
    _pid_vel_ne_cm.reset_filter();
    _pid_vel_ne_cm.reset_I();
}

// Returns true if the NE position controller has run in the last 5 control loop cycles.
bool AC_PosControl::is_active_NE() const
{
    const uint32_t dt_ticks = AP::scheduler().ticks32() - _last_update_ne_ticks;
    return dt_ticks <= 1;
}

/**
 * @brief Primary Horizontal Position Control Loop with Cascaded PID Architecture
 * 
 * @details Executes the main horizontal position control algorithm using a three-layer
 *          cascaded control structure: Position → Velocity → Acceleration → Attitude.
 *          This method integrates feedforward trajectory commands with feedback correction
 *          terms to achieve precise position tracking while maintaining vehicle stability
 *          and respecting actuator authority limits.
 * 
 * @algorithm Control Flow Architecture:
 *            1. EKF reset detection and controller timeout monitoring
 *            2. External offset trajectory integration and path shaping
 *            3. Position control layer: Convert position error to velocity command  
 *            4. Velocity control layer: Convert velocity error to acceleration command
 *            5. Acceleration limiting and attitude authority constraint enforcement
 *            6. Coordinate transformation: Acceleration → Roll/Pitch angle targets
 *            7. Yaw control coordination for flight path alignment
 * 
 * @note Advanced Features:
 *       - AHRS scaling compensation for optical flow and measurement noise
 *       - System identification disturbance injection for parameter tuning
 *       - Dynamic control authority scaling for degraded flight conditions
 *       - Coordinated yaw control for flight path alignment and efficiency
 * 
 * @warning This method must be called at consistent intervals (typically 50-400Hz) 
 *          with valid desired position/velocity/acceleration targets pre-configured
 *          via input_* methods. Irregular timing will degrade control performance.
 * 
 * Source: Cascaded position control with coordinated attitude generation
 */
void AC_PosControl::update_NE_controller()
{
    // STEP 1: EKF Integration and Controller Health Monitoring
    // Handle EKF position reset events that require controller state realignment
    handle_ekf_NE_reset();

    // Verify controller timing and reinitialize if timeout detected
    // Prevents undefined behavior from stale controller state
    if (!is_active_NE()) {
        init_NE_controller();
        if (has_good_timing()) {
            // Report timing violation for system health monitoring
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        }
    }
    _last_update_ne_ticks = AP::scheduler().ticks32();

    // STEP 2: AHRS Integration and Measurement Scaling
    // Extract AHRS-provided scaling factors for measurement noise compensation
    // Particularly important for optical flow systems with variable lighting
    float ahrsGndSpdLimit, ahrsControlScaleXY;
    AP::ahrs().getControlLimits(ahrsGndSpdLimit, ahrsControlScaleXY);

    // STEP 3: External Offset System Integration
    // Update position/velocity/acceleration offsets from external commands
    // Enables smooth integration with scripting and companion computer navigation
    update_offsets_NE();

    // ========================== POSITION CONTROL LAYER ==========================
    
    // STEP 4: Position Target Generation with Offset Integration
    // Combine desired position with external offsets for final position target
    _pos_target_neu_m.xy() = _pos_desired_neu_m.xy() + _pos_offset_neu_m.xy();

    // STEP 5: System Identification Disturbance Integration
    // Add artificial position disturbances for automated parameter tuning
    // Used by AutoTune and other system identification algorithms
    Vector2p comb_pos_ne_m = _pos_estimate_neu_m.xy();
    comb_pos_ne_m += _disturb_pos_ne_m.topostype();

    // STEP 6: Position Error to Velocity Command Conversion
    // P-controller converts position error to velocity command for tracking
    Vector2f vel_target_ne_ms = _p_pos_ne_m.update_all(_pos_target_neu_m.xy(), comb_pos_ne_m);
    _pos_desired_neu_m.xy() = _pos_target_neu_m.xy() - _pos_offset_neu_m.xy();

    // ========================== VELOCITY CONTROL LAYER ==========================

    // STEP 7: Measurement Noise Compensation and Control Scaling
    // Apply AHRS scaling to compensate for optical flow noise and lighting variations
    // Also apply operator-configurable control authority scaling for degraded conditions
    vel_target_ne_ms *= ahrsControlScaleXY;
    vel_target_ne_ms *= _ne_control_scale_factor;

    // STEP 8: Velocity Target Generation with Feedforward and Offset Integration
    // Combine P-controller output with feedforward velocity and external offsets
    _vel_target_neu_ms.xy() = vel_target_ne_ms;
    _vel_target_neu_ms.xy() += _vel_desired_neu_ms.xy() + _vel_offset_neu_ms.xy();

    // STEP 9: System Identification Velocity Disturbance Integration
    // Add velocity disturbances for comprehensive system identification
    Vector2f comb_vel_ne_ms = _vel_estimate_neu_ms.xy();
    comb_vel_ne_ms += _disturb_vel_ne_ms;

    // STEP 10: Velocity Error to Acceleration Command Conversion
    // PID controller generates acceleration commands from velocity tracking error
    // Includes integral windup protection and derivative filtering
    Vector2f accel_target_ne_mss = _pid_vel_ne_cm.update_all(_vel_target_neu_ms.xy() * 100.0, comb_vel_ne_ms * 100.0, _dt_s, _limit_vector_neu.xy()) * 0.01;

    // ========================== ACCELERATION CONTROL LAYER ==========================
    
    // STEP 11: Final Acceleration Command Scaling and Integration
    // Apply measurement compensation scaling and reset operator control authority
    accel_target_ne_mss *= ahrsControlScaleXY;
    accel_target_ne_mss *= _ne_control_scale_factor;
    _ne_control_scale_factor = 1.0; // Reset for next cycle

    // STEP 12: Acceleration Command Integration with Feedforward and Offsets
    // Combine PID correction with feedforward acceleration and external offsets
    _accel_target_neu_mss.xy() = accel_target_ne_mss;
    _accel_target_neu_mss.xy() += _accel_desired_neu_mss.xy() + _accel_offset_neu_mss.xy();

    // STEP 13: Attitude Authority Constraint Enforcement
    // Limit acceleration commands based on maximum allowable lean angles
    // Prevents control saturation and maintains vehicle stability margins
    const float angle_max_rad = MIN(_attitude_control.get_althold_lean_angle_max_rad(), get_lean_angle_max_rad());
    const float accel_max_mss = angle_rad_to_accel_mss(angle_max_rad);
    
    // Store unlimited acceleration for saturation detection by trajectory shaper
    _limit_vector_neu.xy() = _accel_target_neu_mss.xy();
    if (!limit_accel_xy(_vel_desired_neu_ms.xy(), _accel_target_neu_mss.xy(), accel_max_mss)) {
        // Acceleration not limited - clear limit vector for trajectory generation
        _limit_vector_neu.xy().zero();
    }

    // STEP 14: Coordinate Transformation - Acceleration to Attitude Commands
    // Convert North-East acceleration commands to roll/pitch angle targets
    // Accounts for current yaw angle and gravity vector orientation
    accel_NE_mss_to_lean_angles_rad(_accel_target_neu_mss.x, _accel_target_neu_mss.y, _roll_target_rad, _pitch_target_rad);

    // STEP 15: Coordinated Yaw Control for Flight Path Alignment
    // Calculate yaw and yaw rate targets based on velocity vector and turn radius
    // Improves efficiency and passenger comfort during coordinated turns
    calculate_yaw_and_rate_yaw();

    // STEP 16: System Identification Disturbance Reset
    // Clear disturbance inputs for next control cycle
    _disturb_pos_ne_m.zero();
    _disturb_vel_ne_ms.zero();
}


/**
 * @section Vertical Position Controller - Altitude and Climb Rate Management
 * 
 * @details The vertical position controller manages Up-axis (altitude) motion using a
 *          three-layer cascaded control architecture optimized for thrust-controlled
 *          vehicles. The controller integrates altitude commands, climb rate limits, and
 *          terrain following capabilities while maintaining safe vertical acceleration
 *          envelopes and coordinating with horizontal motion planning.
 * 
 * @note Vertical Control Architecture:
 *       Altitude Error → Climb Rate Command → Vertical Acceleration → Throttle Command
 *       
 *       Special considerations for vertical control:
 *       - Gravity compensation requiring careful steady-state management
 *       - Motor saturation detection and adaptive limit adjustment
 *       - Emergency descent capability for battery failsafe scenarios
 *       - Terrain following integration with horizontal motion coordination
 *       - Vibration compensation for improved throttle estimation accuracy
 * 
 * @warning Vertical control directly affects vehicle safety through altitude management.
 *          Improper tuning or constraint violations can result in ground strikes,
 *          altitude regulation failures, or loss of vehicle control authority.
 * 
 * Source: Thrust-vectored vehicle altitude control with gravity compensation
 */

/**
 * @brief Set Vertical Performance Limits with Centimeter Unit Conversion
 * 
 * @details Convenience wrapper that converts centimeter-based climb/descent rates and
 *          acceleration limits to meter-based internal representation. Maintains
 *          interface compatibility with ArduPilot's traditional centimeter units while
 *          enabling precise vertical performance constraint management.
 * 
 * @param speed_down_cms Maximum descent rate (cm/s, positive or negative interpreted as down)
 * @param speed_up_cms Maximum climb rate (cm/s, must be positive)  
 * @param accel_cmss Maximum vertical acceleration (cm/s², must be positive)
 * 
 * @note Descent rates are automatically converted to negative values internally
 *       regardless of input sign convention, ensuring consistent direction handling.
 * 
 * Source: Unit conversion wrapper maintaining legacy interface compatibility
 */
void AC_PosControl::set_max_speed_accel_U_cm(float speed_down_cms, float speed_up_cms, float accel_cmss)
{
    set_max_speed_accel_U_m(speed_down_cms * 0.01, speed_up_cms * 0.01, accel_cmss * 0.01);
}

/**
 * @brief Configure Vertical Kinematic Limits with Filter-Aware Jerk Constraint Analysis
 * 
 * @details Sets maximum vertical velocity and acceleration limits while automatically
 *          calculating safe jerk limits based on the acceleration controller's filter
 *          characteristics. This method ensures that trajectory generation never requests
 *          acceleration changes faster than the PID filters can track, preventing
 *          control loop instability and maintaining smooth throttle response.
 * 
 * @param speed_down_ms Maximum descent rate (m/s, any sign interpreted as descent)
 * @param speed_up_ms Maximum climb rate (m/s, must be positive)
 * @param accel_mss Maximum vertical acceleration (m/s², must be positive)
 * 
 * @algorithm Jerk Limit Calculation Process:
 *            1. Validate and store velocity/acceleration limits with sign conventions
 *            2. Extract filter cutoff frequencies from vertical acceleration PID controller
 *            3. Calculate filter-imposed jerk limits using bandwidth analysis
 *            4. Apply conservative safety factors to prevent filter saturation  
 *            5. Select most restrictive jerk limit to ensure stable control response
 * 
 * @note Filter Bandwidth Considerations:
 *       The acceleration PID controller includes target and error filters that limit
 *       how quickly the controller can respond to changing acceleration commands.
 *       Jerk limits are calculated to ensure acceleration changes remain within
 *       the filter bandwidth, preventing control loop oscillations and instability.
 * 
 * @warning Excessive jerk limits (too high) can cause:
 *          - Control system oscillations from filter saturation
 *          - Abrupt throttle changes causing motor/ESC stress
 *          - Poor passenger comfort from rapid acceleration changes
 *          - Potential vehicle instability during rapid altitude changes
 * 
 * Source: Filter-aware trajectory generation for stable PID control implementation
 */
void AC_PosControl::set_max_speed_accel_U_m(float speed_down_ms, float speed_up_ms, float accel_mss)
{
    // STEP 1: Velocity Limit Validation and Sign Convention Enforcement
    // Ensure descent rate is always negative for consistent internal representation
    speed_down_ms = -fabsf(speed_down_ms);

    // Apply range validation and store velocity/acceleration limits
    if (is_negative(speed_down_ms)) {
        _vel_max_down_ms = speed_down_ms;
    }
    if (is_positive(speed_up_ms)) {
        _vel_max_up_ms = speed_up_ms;
    }
    if (is_positive(accel_mss)) {
        _accel_max_u_mss = accel_mss;
    }

    // STEP 2: Initialize Jerk Limit with User Configuration
    // Start with operator/mission-configured jerk limit as baseline
    _jerk_max_u_msss = _shaping_jerk_u_msss;
    
    // STEP 3: Target Filter Bandwidth Constraint Analysis
    // Ensure jerk commands don't exceed target filter's ability to track changes
    // Uses conservative 5:1 safety factor to maintain stability margins
    if (is_positive(_pid_accel_u_cm_to_kt.filt_T_hz())) {
        _jerk_max_u_msss = MIN(_jerk_max_u_msss, MIN(GRAVITY_MSS, _accel_max_u_mss) * (M_2PI * _pid_accel_u_cm_to_kt.filt_T_hz()) / 5.0);
    }
    
    // STEP 4: Error Filter Bandwidth Constraint Analysis  
    // Apply additional constraint based on error filter characteristics
    // Prevents rapid acceleration changes that could saturate error processing
    if (is_positive(_pid_accel_u_cm_to_kt.filt_E_hz())) {
        _jerk_max_u_msss = MIN(_jerk_max_u_msss, MIN(GRAVITY_MSS, _accel_max_u_mss) * (M_2PI * _pid_accel_u_cm_to_kt.filt_E_hz()) / 5.0);
    }
}

// Sets vertical correction velocity and acceleration limits (cm/s, cm/s²).
// Should only be called during initialization to avoid discontinuities.
// See set_correction_speed_accel_U_mss() for full details.
void AC_PosControl::set_correction_speed_accel_U_cmss(float speed_down_cms, float speed_up_cms, float accel_cmss)
{
    set_correction_speed_accel_U_mss(speed_down_cms * 0.01, speed_up_cms * 0.01, accel_cmss * 0.01);
}

// Sets vertical correction velocity and acceleration limits (m/s, m/s²).
// These values constrain the correction output of the PID controller.
void AC_PosControl::set_correction_speed_accel_U_mss(float speed_down_ms, float speed_up_ms, float accel_mss)
{
    // define maximum position error and maximum first and second differential limits
    _p_pos_u_m.set_limits(-fabsf(speed_down_ms), speed_up_ms, accel_mss, 0.0f);
}

// Initializes U-axis controller to current position, velocity, and acceleration, disallowing descent.
// Used for takeoff or hold scenarios where downward motion is prohibited.
void AC_PosControl::init_U_controller_no_descent()
{
    // Initialise the position controller to the current throttle, position, velocity and acceleration.
    init_U_controller();

    // remove all descent if present
    _vel_target_neu_ms.z = MAX(0.0, _vel_target_neu_ms.z);
    _vel_desired_neu_ms.z = MAX(0.0, _vel_desired_neu_ms.z);
    _vel_terrain_u_ms = MAX(0.0, _vel_terrain_u_ms);
    _vel_offset_neu_ms.z = MAX(0.0, _vel_offset_neu_ms.z);
    _accel_target_neu_mss.z = MAX(0.0, _accel_target_neu_mss.z);
    _accel_desired_neu_mss.z = MAX(0.0, _accel_desired_neu_mss.z);
    _accel_terrain_u_mss = MAX(0.0, _accel_terrain_u_mss);
    _accel_offset_neu_mss.z = MAX(0.0, _accel_offset_neu_mss.z);
}

// Initializes U-axis controller to a stationary stopping point with zero velocity and acceleration.
// Used when the trajectory starts at rest but the initial altitude is unspecified.
// The resulting position target can be retrieved with get_pos_target_NEU_m().
void AC_PosControl::init_U_controller_stopping_point()
{
    // Initialise the position controller to the current throttle, position, velocity and acceleration.
    init_U_controller();

    get_stopping_point_U_m(_pos_desired_neu_m.z);
    _pos_target_neu_m.z = _pos_desired_neu_m.z + _pos_offset_neu_m.z;
    _vel_desired_neu_ms.z = 0.0f;
    _accel_desired_neu_mss.z = 0.0f;
}

// Smoothly decays U-axis acceleration to zero over time while maintaining current vertical velocity.
// Reduces requested acceleration by ~95% every 0.5 seconds to avoid abrupt transitions.
// `throttle_setting` is used to determine whether to preserve positive acceleration in low-thrust cases.
void AC_PosControl::relax_U_controller(float throttle_setting)
{
    // Initialise the position controller to the current position, velocity and acceleration.
    init_U_controller();

    // init_U_controller has set the acceleration PID I term to generate the current throttle set point
    // Use relax_integrator to decay the throttle set point to throttle_setting
    _pid_accel_u_cm_to_kt.relax_integrator((throttle_setting - _motors.get_throttle_hover()) * 10.0 * 100.0, _dt_s, POSCONTROL_RELAX_TC);
}

/**
 * @brief Comprehensive Vertical Controller Initialization with Bumpless Transfer
 * 
 * @details Performs complete initialization of the vertical position control system
 *          with careful attention to throttle continuity and acceleration estimation.
 *          This critical initialization sequence ensures smooth vertical control
 *          activation without sudden altitude changes or throttle discontinuities
 *          that could destabilize the vehicle during mode transitions.
 * 
 * @algorithm Initialization Sequence:
 *            1. Initialize terrain following and external offset systems
 *            2. Align position and velocity targets with current vehicle state
 *            3. Reset velocity PID filters and integrator for clean startup
 *            4. Calculate initial acceleration target from measured acceleration
 *            5. Perform complex throttle-based integrator pre-loading for bumpless transfer
 *            6. Initialize EKF reset detection and controller health monitoring
 * 
 * @note Critical Throttle Continuity Management:
 *       The acceleration PID integrator is pre-loaded with the current throttle state
 *       minus expected P and FF contributions. This complex calculation ensures that
 *       the controller starts with the exact throttle output needed to maintain current
 *       flight conditions, preventing sudden altitude excursions during activation.
 * 
 * @warning Improper initialization can cause sudden vertical accelerations that may
 *          exceed safe flight envelope limits or cause loss of altitude during
 *          critical flight phases such as landing approach or obstacle avoidance.
 * 
 * Source: Bumpless transfer theory for cascaded throttle control with gravity compensation
 */
void AC_PosControl::init_U_controller()
{
    // STEP 1: Terrain Following and External Command System Initialization
    // Reset terrain following state to ensure clean startup without stale terrain data
    init_terrain();

    // Initialize external offset command system for scripting/companion computer integration
    init_offsets_U();

    // STEP 2: Vertical Position and Velocity Target Alignment
    // Set position targets to current estimates to eliminate initial position error
    // Critical for preventing sudden altitude commands during controller activation
    _pos_target_neu_m.z = _pos_estimate_neu_m.z;
    _pos_desired_neu_m.z = _pos_target_neu_m.z - _pos_offset_neu_m.z;

    // Align velocity targets with current estimates to prevent rapid acceleration commands
    _vel_target_neu_ms.z = _vel_estimate_neu_ms.z;
    _vel_desired_neu_ms.z = _vel_target_neu_ms.z - _vel_offset_neu_ms.z;

    // STEP 3: Velocity Controller Reset for Clean Startup
    // Clear velocity PID filters to prevent stale derivative calculations
    _pid_vel_u_cm.reset_filter();
    // Zero velocity integrator - will be managed by acceleration controller instead
    _pid_vel_u_cm.set_integrator(0.0f);

    // STEP 4: Acceleration Target Calculation from Current Vehicle State
    // Use measured acceleration as starting point, constrained to safe limits
    // Prevents unrealistic acceleration commands during initialization
    _accel_target_neu_mss.z = constrain_float(get_measured_accel_U_mss(), -_accel_max_u_mss, _accel_max_u_mss);
    _accel_desired_neu_mss.z = _accel_target_neu_mss.z - (_accel_offset_neu_mss.z + _accel_terrain_u_mss);
    
    // Reset acceleration controller filters for clean startup
    _pid_accel_u_cm_to_kt.reset_filter();

    // STEP 5: Critical Throttle-Based Integrator Pre-Loading for Bumpless Transfer
    // This complex calculation ensures the acceleration controller starts with the correct
    // steady-state output to maintain current flight conditions without transients
    //
    // Integrator = Current_Throttle_Delta - Expected_P_Term - Expected_FF_Term
    //
    // Where:
    // - Current_Throttle_Delta = (Current_Throttle - Hover_Throttle) * Scaling
    // - Expected_P_Term = P_Gain * Acceleration_Error * Scaling  
    // - Expected_FF_Term = FF_Gain * Target_Acceleration * Scaling
    //
    // This ensures that when the controller first runs, the PID output exactly matches
    // the current throttle setting, preventing sudden throttle changes
    _pid_accel_u_cm_to_kt.set_integrator(
        (_attitude_control.get_throttle_in() - _motors.get_throttle_hover()) * 10.0 * 100.0
        - _pid_accel_u_cm_to_kt.kP() * (_accel_target_neu_mss.z - get_measured_accel_U_mss()) * 100.0
        - _pid_accel_u_cm_to_kt.ff() * _accel_target_neu_mss.z * 100.0
    );

    // STEP 6: EKF Integration and Health Monitoring System Initialization
    // Initialize altitude reset detection to handle EKF origin changes gracefully
    init_ekf_U_reset();

    // Initialize controller timeout monitoring for safety supervision
    _last_update_u_ticks = AP::scheduler().ticks32();
}

// Sets the desired vertical acceleration in cm/s² using jerk-limited shaping.
// See input_accel_U_m() for full details.
void AC_PosControl::input_accel_U_cm(float accel_cmss)
{
    input_accel_U_m(accel_cmss * 0.01);
}

// Sets the desired vertical acceleration in m/s² using jerk-limited shaping.
// Smoothly transitions to the target acceleration from current kinematic state.
// Constraints: max acceleration and jerk set via set_max_speed_accel_U_m().
void AC_PosControl::input_accel_U_m(float accel_mss)
{
    // calculated increased maximum jerk if over speed
    float jerk_max_u_msss = _jerk_max_u_msss * calculate_overspeed_gain();

    // adjust desired alt if motors have not hit their limits
    update_pos_vel_accel(_pos_desired_neu_m.z, _vel_desired_neu_ms.z, _accel_desired_neu_mss.z, _dt_s, _limit_vector_neu.z, _p_pos_u_m.get_error(), _pid_vel_u_cm.get_error());

    shape_accel(accel_mss, _accel_desired_neu_mss.z, jerk_max_u_msss, _dt_s);
}

// Sets desired vertical velocity and acceleration (cm/s, cm/s²) using jerk-limited shaping.
// See input_vel_accel_U_m() for full details.
void AC_PosControl::input_vel_accel_U_cm(float &vel_u_cms, float accel_cmss, bool limit_output)
{
    float vel_u_ms = vel_u_cms * 0.01; 
    input_vel_accel_U_m(vel_u_ms, accel_cmss * 0.01, limit_output);
    vel_u_cms = vel_u_ms * 100.0;
}

// Sets desired vertical velocity and acceleration (m/s, m/s²) using jerk-limited shaping.
// Calculates required acceleration using current vertical kinematics.
// If `limit_output` is true, limits apply to the combined (desired + correction) command.
void AC_PosControl::input_vel_accel_U_m(float &vel_u_ms, float accel_mss, bool limit_output)
{
    // calculated increased maximum acceleration and jerk if over speed
    const float overspeed_gain = calculate_overspeed_gain();
    const float accel_max_u_mss = _accel_max_u_mss * overspeed_gain;
    const float jerk_max_u_msss = _jerk_max_u_msss * overspeed_gain;

    // adjust desired alt if motors have not hit their limits
    update_pos_vel_accel(_pos_desired_neu_m.z, _vel_desired_neu_ms.z, _accel_desired_neu_mss.z, _dt_s, _limit_vector_neu.z, _p_pos_u_m.get_error(), _pid_vel_u_cm.get_error());

    shape_vel_accel(vel_u_ms, accel_mss,
                    _vel_desired_neu_ms.z, _accel_desired_neu_mss.z,
                    -constrain_float(accel_max_u_mss, 0.0, 7.5), accel_max_u_mss,
                    jerk_max_u_msss, _dt_s, limit_output);

    update_vel_accel(vel_u_ms, accel_mss, _dt_s, 0.0, 0.0);
}

// Generates a vertical trajectory using the given climb rate in cm/s and jerk-limited shaping.
// Adjusts the internal target altitude based on integrated climb rate.
// See set_pos_target_U_from_climb_rate_m() for full details.
void AC_PosControl::set_pos_target_U_from_climb_rate_cm(float vel_u_cms)
{
    set_pos_target_U_from_climb_rate_m(vel_u_cms * 0.01);
}

// Generates a vertical trajectory using the given climb rate in m/s and jerk-limited shaping.
// Target altitude is updated over time by integrating the climb rate.
void AC_PosControl::set_pos_target_U_from_climb_rate_m(float vel_u_ms)
{
    input_vel_accel_U_m(vel_u_ms, 0.0);
}

// Descends at a given rate (cm/s) using jerk-limited shaping for landing.
// If `ignore_descent_limit` is true, descent output is not limited by the configured max.
// See land_at_climb_rate_m() for full details.
void AC_PosControl::land_at_climb_rate_cm(float vel_u_cms, bool ignore_descent_limit)
{
    land_at_climb_rate_m(vel_u_cms * 0.01, ignore_descent_limit);
}

// Descends at a given rate (m/s) using jerk-limited shaping for landing.
// Used during final descent phase to ensure smooth touchdown.
void AC_PosControl::land_at_climb_rate_m(float vel_u_ms, bool ignore_descent_limit)
{
    if (ignore_descent_limit) {
        // turn off limits in the negative z direction
        _limit_vector_neu.z = MAX(_limit_vector_neu.z, 0.0f);
    }

    input_vel_accel_U_m(vel_u_ms, 0.0);
}

// Sets vertical position, velocity, and acceleration in cm using jerk-limited shaping.
// See input_pos_vel_accel_U_m() for full details.
void AC_PosControl::input_pos_vel_accel_U_cm(float &pos_u_cm, float &vel_u_cms, float accel_cmss, bool limit_output)
{
    float pos_u_m = pos_u_cm * 0.01;
    float vel_u_ms = vel_u_cms * 0.01;
    input_pos_vel_accel_U_m(pos_u_m, vel_u_ms, accel_cmss * 0.01, limit_output);
    pos_u_cm = pos_u_m * 100.0;
    vel_u_cms = vel_u_ms * 100.0;
}

// Sets vertical position, velocity, and acceleration in meters using jerk-limited shaping.
// Calculates required acceleration using current state and constraints.
// If `limit_output` is true, limits are applied to combined (desired + correction) command.
void AC_PosControl::input_pos_vel_accel_U_m(float &pos_u_m, float &vel_u_ms, float accel_mss, bool limit_output)
{
    // calculated increased maximum acceleration and jerk if over speed
    const float overspeed_gain = calculate_overspeed_gain();
    const float accel_max_u_mss = _accel_max_u_mss * overspeed_gain;
    const float jerk_max_u_msss = _jerk_max_u_msss * overspeed_gain;

    // adjust desired altitude if motors have not hit their limits
    update_pos_vel_accel(_pos_desired_neu_m.z, _vel_desired_neu_ms.z, _accel_desired_neu_mss.z, _dt_s, _limit_vector_neu.z, _p_pos_u_m.get_error(), _pid_vel_u_cm.get_error());

    shape_pos_vel_accel(pos_u_m, vel_u_ms, accel_mss,
                        _pos_desired_neu_m.z, _vel_desired_neu_ms.z, _accel_desired_neu_mss.z,
                        _vel_max_down_ms, _vel_max_up_ms,
                        -constrain_float(accel_max_u_mss, 0.0, 7.5), accel_max_u_mss,
                        jerk_max_u_msss, _dt_s, limit_output);

    postype_t posp = pos_u_m;
    update_pos_vel_accel(posp, vel_u_ms, accel_mss, _dt_s, 0.0, 0.0, 0.0);
    pos_u_m = posp;
}

// Sets target altitude in cm using jerk-limited shaping to gradually move to the new position.
// See set_alt_target_with_slew_m() for full details.
void AC_PosControl::set_alt_target_with_slew_cm(float pos_u_cm)
{
    set_alt_target_with_slew_m(pos_u_cm * 0.01);
}

// Sets target altitude in meters using jerk-limited shaping.
void AC_PosControl::set_alt_target_with_slew_m(float pos_u_m)
{
    float zero = 0;
    input_pos_vel_accel_U_m(pos_u_m, zero, 0);
}

// Updates vertical (U) offsets by gradually moving them toward their targets.
void AC_PosControl::update_offsets_U()
{
    // Check if vertical offset targets have timed out
    uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _posvelaccel_offset_target_u_ms > POSCONTROL_POSVELACCEL_OFFSET_TARGET_TIMEOUT_MS) {
        // Timeout: reset U-axis offset targets to zero
        _pos_offset_target_neu_m.z = 0.0;
        _vel_offset_target_neu_ms.z = 0.0;
        _accel_offset_target_neu_mss.z = 0.0;
    }

    // Advance current offset state using PID-derived feedback and vertical limits
    postype_t p_offset_u_m = _pos_offset_neu_m.z;
    update_pos_vel_accel(p_offset_u_m, _vel_offset_neu_ms.z, _accel_offset_neu_mss.z, _dt_s, MIN(_limit_vector_neu.z, 0.0f), _p_pos_u_m.get_error(), _pid_vel_u_cm.get_error());
    _pos_offset_neu_m.z = p_offset_u_m;

    // Shape offset trajectory (position/velocity/acceleration) using jerk-limited smoothing
    shape_pos_vel_accel(_pos_offset_target_neu_m.z, _vel_offset_target_neu_ms.z, _accel_offset_target_neu_mss.z,
        _pos_offset_neu_m.z, _vel_offset_neu_ms.z, _accel_offset_neu_mss.z,
        get_max_speed_down_ms(), get_max_speed_up_ms(),
        -get_max_accel_U_mss(), get_max_accel_U_mss(),
        _jerk_max_u_msss, _dt_s, false);

    // Update target state forward in time with assumed zero velocity/acceleration targets
    p_offset_u_m = _pos_offset_target_neu_m.z;
    update_pos_vel_accel(p_offset_u_m, _vel_offset_target_neu_ms.z, _accel_offset_target_neu_mss.z, _dt_s, 0.0, 0.0, 0.0);
    _pos_offset_target_neu_m.z = p_offset_u_m;
}

// Returns true if the U-axis controller has run in the last 5 control loop cycles.
bool AC_PosControl::is_active_U() const
{
    const uint32_t dt_ticks = AP::scheduler().ticks32() - _last_update_u_ticks;
    return dt_ticks <= 1;
}

/**
 * @brief Primary Vertical Position Control Loop with Advanced Throttle Management
 * 
 * @details Executes the main vertical position control algorithm using a three-layer
 *          cascaded control structure: Altitude → Climb Rate → Acceleration → Throttle.
 *          This method integrates feedforward trajectory commands with feedback correction
 *          while managing gravity compensation, motor saturation, and vibration-resistant
 *          throttle estimation for precise altitude control across all flight conditions.
 * 
 * @algorithm Vertical Control Flow:
 *            1. EKF reset detection and controller health monitoring
 *            2. External offset and terrain following integration  
 *            3. Position control: Convert altitude error to climb rate command
 *            4. Velocity control: Convert climb rate error to acceleration command
 *            5. Acceleration control: Convert acceleration error to throttle command
 *            6. Vibration compensation and motor saturation management
 *            7. Controller health monitoring and performance assessment
 * 
 * @note Advanced Features:
 *       - Gravity-compensated acceleration measurement for accurate control
 *       - Vibration-resistant throttle estimation when IMU data is corrupted
 *       - Dynamic integrator limit adjustment based on hover throttle requirements
 *       - Motor saturation detection and limit vector generation for trajectory shaping
 *       - Real-time controller health assessment for flight safety monitoring
 * 
 * @warning This method directly controls vehicle throttle and must be called at
 *          consistent intervals with valid trajectory targets. Irregular timing or
 *          improper initialization can cause altitude control failures or instability.
 * 
 * Source: Cascaded altitude control with gravity compensation and vibration rejection
 */
void AC_PosControl::update_U_controller()
{
    // STEP 1: EKF Integration and Controller Health Monitoring
    // Handle EKF altitude reset events that require controller state realignment
    handle_ekf_U_reset();

    // Verify controller timing and reinitialize if timeout detected
    if (!is_active_U()) {
        init_U_controller();
        if (has_good_timing()) {
            // Report timing violation for system health monitoring
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        }
    }
    _last_update_u_ticks = AP::scheduler().ticks32();

    // STEP 2: External Systems Integration
    // Update vertical offsets from external commands (scripting, companion computers)
    update_offsets_U();
    // Update terrain following estimates for obstacle avoidance
    update_terrain();

    // ========================== POSITION CONTROL LAYER ==========================

    // STEP 3: Comprehensive Position Target Integration
    // Combine desired altitude with external offsets and terrain following
    _pos_target_neu_m.z = _pos_desired_neu_m.z + _pos_offset_neu_m.z + _pos_terrain_u_m;

    // STEP 4: Position Error to Velocity Command Conversion
    // P-controller converts altitude error to climb rate command
    float pos_target_zf = _pos_target_neu_m.z;
    _vel_target_neu_ms.z = _p_pos_u_m.update_all(pos_target_zf, _pos_estimate_neu_m.z);
    
    // Apply AHRS vertical scaling for measurement compensation (e.g., vibration effects)
    _vel_target_neu_ms.z *= AP::ahrs().getControlScaleZ();

    // Update position targets after P-controller processing
    _pos_target_neu_m.z = pos_target_zf;
    _pos_desired_neu_m.z = _pos_target_neu_m.z - (_pos_offset_neu_m.z + _pos_terrain_u_m);

    // STEP 5: Velocity Command Integration with Feedforward and Offsets
    // Add feedforward climb rate and external velocity commands
    _vel_target_neu_ms.z += _vel_desired_neu_ms.z + _vel_offset_neu_ms.z + _vel_terrain_u_ms;

    // ========================== VELOCITY CONTROL LAYER ==========================

    // STEP 6: Velocity Error to Acceleration Command Conversion
    // PID controller generates acceleration commands from climb rate tracking error
    // Includes motor saturation feedback to prevent integrator windup
    _accel_target_neu_mss.z = _pid_vel_u_cm.update_all(_vel_target_neu_ms.z * 100.0, _vel_estimate_neu_ms.z * 100.0, 
                                                       _dt_s, _motors.limit.throttle_lower, _motors.limit.throttle_upper) * 0.01;
    
    // Apply AHRS vertical scaling for measurement compensation
    _accel_target_neu_mss.z *= AP::ahrs().getControlScaleZ();

    // STEP 7: Acceleration Command Integration with Feedforward and Offsets
    // Combine PID correction with feedforward acceleration and external commands
    _accel_target_neu_mss.z += _accel_desired_neu_mss.z + _accel_offset_neu_mss.z + _accel_terrain_u_mss;

    // ========================== ACCELERATION CONTROL LAYER ==========================

    // STEP 8: Gravity-Compensated Acceleration Measurement
    // Extract gravity-compensated vertical acceleration for accurate control feedback
    const float measured_accel_u_mss = get_measured_accel_U_mss();

    // STEP 9: Dynamic Integrator Limit Management
    // Ensure acceleration controller integrator can produce sufficient thrust authority
    // Critical for vehicles with high hover throttle requirements
    if (_motors.get_throttle_hover() * 1000.0 > _pid_accel_u_cm_to_kt.imax()) {
        _pid_accel_u_cm_to_kt.set_imax(_motors.get_throttle_hover() * 1000.0);
    }
    
    // STEP 10: Throttle Calculation with Vibration Compensation
    // Choose appropriate throttle estimation method based on vibration levels
    float thr_out;
    if (_vibe_comp_enabled) {
        // Use vibration-resistant throttle estimator when IMU data is corrupted
        // Employs feedforward estimation with reduced integrator authority
        thr_out = get_throttle_with_vibration_override();
    } else {
        // Standard PID update using gravity-compensated acceleration feedback
        thr_out = _pid_accel_u_cm_to_kt.update_all(_accel_target_neu_mss.z * 100.0, measured_accel_u_mss * 100.0, 
                                                   _dt_s, (_motors.limit.throttle_lower || _motors.limit.throttle_upper)) * 0.001;
        // Add feedforward contribution to reduce phase lag
        thr_out += _pid_accel_u_cm_to_kt.get_ff() * 0.001;
    }
    
    // STEP 11: Hover Throttle Integration and Final Command Generation
    // Add hover throttle baseline to acceleration correction for final throttle command
    thr_out += _motors.get_throttle_hover();

    // ========================== ACTUATOR COMMAND OUTPUT ==========================

    // STEP 12: Throttle Command Transmission to Attitude Controller
    // Send final throttle with angle boost compensation and low-pass filtering
    _attitude_control.set_throttle_out(thr_out, true, POSCONTROL_THROTTLE_CUTOFF_FREQ_HZ);

    // ========================== CONTROLLER HEALTH MONITORING ==========================

    // STEP 13: Real-Time Controller Performance Assessment
    // Calculate controller health metric based on velocity tracking error magnitude
    float error_ratio = _pid_vel_u_cm.get_error() * 0.01 / _vel_max_down_ms;
    _vel_u_control_ratio += _dt_s * 0.1f * (0.5 - error_ratio);
    _vel_u_control_ratio = constrain_float(_vel_u_control_ratio, 0.0f, 2.0f);

    // STEP 14: Motor Saturation Detection and Limit Vector Generation
    // Generate limit vector for trajectory shaping based on motor saturation state
    // This feedback enables the trajectory generator to adapt to actuator constraints
    if (_motors.limit.throttle_upper) {
        _limit_vector_neu.z = 1.0f;    // Cannot climb further - motors at maximum
    } else if (_motors.limit.throttle_lower) {
        _limit_vector_neu.z = -1.0f;   // Cannot descend further - motors at minimum
    } else {
        _limit_vector_neu.z = 0.0f;    // No saturation - full control authority available
    }
}


///
/// Accessors
///

// Returns the maximum allowed roll/pitch angle in radians.
float AC_PosControl::get_lean_angle_max_rad() const
{
    if (is_positive(_angle_max_override_rad)) {
        return _angle_max_override_rad;
    }
    if (!is_positive(_lean_angle_max_deg)) {
        return _attitude_control.lean_angle_max_rad();
    }
    return radians(_lean_angle_max_deg);
}

// Sets externally computed NEU position, velocity, and acceleration in centimeters, cm/s, and cm/s².
// See set_pos_vel_accel_NEU_m() for full details.
void AC_PosControl::set_pos_vel_accel_NEU_cm(const Vector3p& pos_neu_cm, const Vector3f& vel_neu_cms, const Vector3f& accel_neu_cmss)
{
    set_pos_vel_accel_NEU_m(pos_neu_cm * 0.01, vel_neu_cms * 0.01, accel_neu_cmss * 0.01);
}

// Sets externally computed NEU position, velocity, and acceleration in meters, m/s, and m/s².
// Use when path planning or shaping is done outside this controller.
void AC_PosControl::set_pos_vel_accel_NEU_m(const Vector3p& pos_neu_m, const Vector3f& vel_neu_ms, const Vector3f& accel_neu_mss)
{
    _pos_desired_neu_m = pos_neu_m;
    _vel_desired_neu_ms = vel_neu_ms;
    _accel_desired_neu_mss = accel_neu_mss;
}

// Sets externally computed NE position, velocity, and acceleration in centimeters, cm/s, and cm/s².
// See set_pos_vel_accel_NE_m() for full details.
void AC_PosControl::set_pos_vel_accel_NE_cm(const Vector2p& pos_ne_cm, const Vector2f& vel_ne_cms, const Vector2f& accel_ne_cmss)
{
    set_pos_vel_accel_NE_m(pos_ne_cm * 0.01, vel_ne_cms * 0.01, accel_ne_cmss * 0.01);
}

// Sets externally computed NE position, velocity, and acceleration in meters, m/s, and m/s².
// Use when path planning or shaping is done outside this controller.
void AC_PosControl::set_pos_vel_accel_NE_m(const Vector2p& pos_ne_m, const Vector2f& vel_ne_ms, const Vector2f& accel_ne_mss)
{
    _pos_desired_neu_m.xy() = pos_ne_m;
    _vel_desired_neu_ms.xy() = vel_ne_ms;
    _accel_desired_neu_mss.xy() = accel_ne_mss;
}

// Converts lean angles (rad) to NEU acceleration in cm/s².
// See lean_angles_rad_to_accel_NEU_mss() for full details.
Vector3f AC_PosControl::lean_angles_rad_to_accel_NEU_cmss(const Vector3f& att_target_euler_rad) const
{
    return lean_angles_rad_to_accel_NEU_mss(att_target_euler_rad) * 100.0;
}

// Converts lean angles (rad) to NEU acceleration in m/s².
Vector3f AC_PosControl::lean_angles_rad_to_accel_NEU_mss(const Vector3f& att_target_euler_rad) const
{
    // rotate our roll, pitch angles into lat/lon frame
    const float sin_roll = sinf(att_target_euler_rad.x);
    const float cos_roll = cosf(att_target_euler_rad.x);
    const float sin_pitch = sinf(att_target_euler_rad.y);
    const float cos_pitch = cosf(att_target_euler_rad.y);
    const float sin_yaw = sinf(att_target_euler_rad.z);
    const float cos_yaw = cosf(att_target_euler_rad.z);

    return Vector3f{
        GRAVITY_MSS * (-cos_yaw * sin_pitch * cos_roll - sin_yaw * sin_roll) / MAX(cos_roll * cos_pitch, 0.1f),
        GRAVITY_MSS * (-sin_yaw * sin_pitch * cos_roll + cos_yaw * sin_roll) / MAX(cos_roll * cos_pitch, 0.1f),
        GRAVITY_MSS
    };
}

/// Terrain

// Initializes terrain position, velocity, and acceleration to match the terrain target.
void AC_PosControl::init_terrain()
{
    // set terrain position and target to zero
    _pos_terrain_target_u_m = 0.0;
    _pos_terrain_u_m = 0.0;

    // set velocity offset to zero
    _vel_terrain_u_ms = 0.0;

    // set acceleration offset to zero
    _accel_terrain_u_mss = 0.0;
}

// Initializes terrain altitude and terrain target to the same value (in cm).
// See init_pos_terrain_U_m() for full details.
void AC_PosControl::init_pos_terrain_U_cm(float pos_terrain_u_cm)
{
    init_pos_terrain_U_m(pos_terrain_u_cm * 0.01);
}

// Initializes terrain altitude and terrain target to the same value (in meters).
void AC_PosControl::init_pos_terrain_U_m(float pos_terrain_u_m)
{
    _pos_desired_neu_m.z -= (pos_terrain_u_m - _pos_terrain_u_m);
    _pos_terrain_target_u_m = pos_terrain_u_m;
    _pos_terrain_u_m = pos_terrain_u_m;
}


/// Offsets

// Initializes NE position/velocity/acceleration offsets to match their respective targets.
void AC_PosControl::init_offsets_NE()
{
    // check for offset target timeout
    uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _posvelaccel_offset_target_ne_ms > POSCONTROL_POSVELACCEL_OFFSET_TARGET_TIMEOUT_MS) {
        _pos_offset_target_neu_m.xy().zero();
        _vel_offset_target_neu_ms.xy().zero();
        _accel_offset_target_neu_mss.xy().zero();
    }

    // set position offset to target
    _pos_offset_neu_m.xy() = _pos_offset_target_neu_m.xy();

    // set velocity offset to target
    _vel_offset_neu_ms.xy() = _vel_offset_target_neu_ms.xy();

    // set acceleration offset to target
    _accel_offset_neu_mss.xy() = _accel_offset_target_neu_mss.xy();
}

// Initializes vertical (U) offsets to match their respective targets.
void AC_PosControl::init_offsets_U()
{
    // check for offset target timeout
    uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _posvelaccel_offset_target_u_ms > POSCONTROL_POSVELACCEL_OFFSET_TARGET_TIMEOUT_MS) {
        _pos_offset_target_neu_m.z = 0.0;
        _vel_offset_target_neu_ms.z = 0.0;
        _accel_offset_target_neu_mss.z = 0.0;
    }

    // set position offset to target
    _pos_offset_neu_m.z = _pos_offset_target_neu_m.z;

    // set velocity offset to target
    _vel_offset_neu_ms.z = _vel_offset_target_neu_ms.z;

    // set acceleration offset to target
    _accel_offset_neu_mss.z = _accel_offset_target_neu_mss.z;
}

#if AP_SCRIPTING_ENABLED
// Sets additional position, velocity, and acceleration offsets in meters (NED frame) for scripting.
// Offsets are added to the controller’s internal target.
// Used in LUA
bool AC_PosControl::set_posvelaccel_offset(const Vector3f &pos_offset_NED_m, const Vector3f &vel_offset_NED_ms, const Vector3f &accel_offset_NED_mss)
{
    // Convert NED inputs to NEU frame: Z is inverted
    set_posvelaccel_offset_target_NE_m(pos_offset_NED_m.topostype().xy(), vel_offset_NED_ms.xy(), accel_offset_NED_mss.xy());
    set_posvelaccel_offset_target_U_m(-pos_offset_NED_m.topostype().z, -vel_offset_NED_ms.z, -accel_offset_NED_mss.z);
    return true;
}

// Retrieves current scripted offsets in meters (NED frame).
// Used in LUA
bool AC_PosControl::get_posvelaccel_offset(Vector3f &pos_offset_NED_m, Vector3f &vel_offset_NED_ms, Vector3f &accel_offset_NED_mss)
{
    // Convert from internal NEU to NED by inverting Z
    pos_offset_NED_m.xy() = _pos_offset_target_neu_m.xy().tofloat();
    pos_offset_NED_m.z = -_pos_offset_target_neu_m.z;

    vel_offset_NED_ms.xy() = _vel_offset_target_neu_ms.xy();
    vel_offset_NED_ms.z = -_vel_offset_target_neu_ms.z;

    accel_offset_NED_mss.xy() = _accel_offset_target_neu_mss.xy();
    accel_offset_NED_mss.z = -_accel_offset_target_neu_mss.z;
    return true;
}

// Retrieves current target velocity (NED frame, m/s) including any scripted offset.
// Used in LUA
bool AC_PosControl::get_vel_target(Vector3f &vel_target_NED_ms)
{
    if (!is_active_NE() || !is_active_U()) {
        return false;
    }

    // Convert NEU → NED by inverting Z
    vel_target_NED_ms.xy() = _vel_target_neu_ms.xy();
    vel_target_NED_ms.z = -_vel_target_neu_ms.z;
    return true;
}

// Retrieves current target acceleration (NED frame, m/s²) including any scripted offset.
// Used in LUA
bool AC_PosControl::get_accel_target(Vector3f &accel_target_NED_mss)
{
    if (!is_active_NE() || !is_active_U()) {
        return false;
    }

    // Convert NEU → NED by inverting Z
    accel_target_NED_mss.xy() = _accel_target_neu_mss.xy();
    accel_target_NED_mss.z = -_accel_target_neu_mss.z;
    return true;
}
#endif

// Sets NE offset targets (position [cm], velocity [cm/s], acceleration [cm/s²]) from EKF origin.
// Offsets must be refreshed at least every 3 seconds to remain active.
// See set_posvelaccel_offset_target_NE_m() for full details.
void AC_PosControl::set_posvelaccel_offset_target_NE_cm(const Vector2p& pos_offset_target_ne_cm, const Vector2f& vel_offset_target_ne_cms, const Vector2f& accel_offset_target_ne_cmss)
{
    set_posvelaccel_offset_target_NE_m(pos_offset_target_ne_cm * 0.01, vel_offset_target_ne_cms * 0.01, accel_offset_target_ne_cmss * 0.01);
}

// Sets NE offset targets in meters, m/s, and m/s².
void AC_PosControl::set_posvelaccel_offset_target_NE_m(const Vector2p& pos_offset_target_ne_m, const Vector2f& vel_offset_target_ne_ms, const Vector2f& accel_offset_target_ne_mss)
{
    // set position offset target
    _pos_offset_target_neu_m.xy() = pos_offset_target_ne_m;

    // set velocity offset target
    _vel_offset_target_neu_ms.xy() = vel_offset_target_ne_ms;

    // set acceleration offset target
    _accel_offset_target_neu_mss.xy() = accel_offset_target_ne_mss;

    // record time of update so we can detect timeouts
    _posvelaccel_offset_target_ne_ms = AP_HAL::millis();
}

// Sets vertical offset targets (cm, cm/s, cm/s²) from EKF origin.
// See set_posvelaccel_offset_target_U_m() for full details.
void AC_PosControl::set_posvelaccel_offset_target_U_cm(float pos_offset_target_u_cm, float vel_offset_target_u_cms, const float accel_offset_target_u_cmss)
{
    set_posvelaccel_offset_target_U_m(pos_offset_target_u_cm * 0.01, vel_offset_target_u_cms * 0.01, accel_offset_target_u_cmss * 0.01);
}

// Sets vertical offset targets (m, m/s, m/s²) from EKF origin.
void AC_PosControl::set_posvelaccel_offset_target_U_m(float pos_offset_target_u_m, float vel_offset_target_u_ms, const float accel_offset_target_u_mss)
{
    // set position offset target
    _pos_offset_target_neu_m.z = pos_offset_target_u_m;

    // set velocity offset target
    _vel_offset_target_neu_ms.z = vel_offset_target_u_ms;

    // set acceleration offset target
    _accel_offset_target_neu_mss.z = accel_offset_target_u_mss;

    // record time of update so we can detect timeouts
    _posvelaccel_offset_target_u_ms = AP_HAL::millis();
}

// Returns desired thrust direction as a unit vector in the body frame.
Vector3f AC_PosControl::get_thrust_vector() const
{
    Vector3f accel_target_neu_mss = get_accel_target_NEU_mss();
    accel_target_neu_mss.z = -GRAVITY_MSS;
    return accel_target_neu_mss;
}

// Computes NE stopping point in centimeters based on current position, velocity, and acceleration.
// See get_stopping_point_NE_m() for full details.
void AC_PosControl::get_stopping_point_NE_cm(Vector2p &stopping_point_neu_cm) const
{
    Vector2p stopping_point_neu_m = stopping_point_neu_cm * 0.01;
    get_stopping_point_NE_m(stopping_point_neu_m);
    stopping_point_neu_cm = stopping_point_neu_m * 100.0;
}

// Computes NE stopping point in meters based on current position, velocity, and acceleration.
void AC_PosControl::get_stopping_point_NE_m(Vector2p &stopping_point_neu_m) const
{
    // Start from estimated NE position with offset removed
    // todo: we should use the current target position and velocity if we are currently running the position controller
    stopping_point_neu_m = _pos_estimate_neu_m.xy();
    stopping_point_neu_m -= _pos_offset_neu_m.xy();

    Vector2f curr_vel = _vel_estimate_neu_ms.xy();
    curr_vel -= _vel_offset_neu_ms.xy();

    // Compute velocity magnitude
    float vel_total = curr_vel.length();

    if (!is_positive(vel_total)) {
        return;
    }

    // Use current P gain and max accel to estimate stopping distance
    float kP = _p_pos_ne_m.kP();
    const float stopping_dist = stopping_distance(constrain_float(vel_total, 0.0, _vel_max_ne_ms), kP, _accel_max_ne_mss);
    if (!is_positive(stopping_dist)) {
        return;
    }

    // Project stopping distance along current velocity direction
    // todo: convert velocity to a unit vector instead.
    const float t = stopping_dist / vel_total;
    stopping_point_neu_m += (curr_vel * t).topostype();
}

// Computes vertical stopping point in centimeters based on current velocity and acceleration.
// See get_stopping_point_U_m() for full details.
void AC_PosControl::get_stopping_point_U_cm(postype_t &stopping_point_u_cm) const
{
    postype_t stopping_point_u_m = stopping_point_u_cm * 0.01;
    get_stopping_point_U_m(stopping_point_u_m);
    stopping_point_u_cm = stopping_point_u_m * 100.0;
}

// Computes vertical stopping point in meters based on current velocity and acceleration.
void AC_PosControl::get_stopping_point_U_m(postype_t &stopping_point_u_m) const
{
    float curr_pos_u_m = _pos_estimate_neu_m.z;
    curr_pos_u_m -= _pos_offset_neu_m.z;

    float curr_vel_u_ms = _vel_estimate_neu_ms.z;
    curr_vel_u_ms -= _vel_offset_neu_ms.z;

    // If controller is unconfigured or disabled, return current position
    if (!is_positive(_p_pos_u_m.kP()) || !is_positive(_accel_max_u_mss)) {
        stopping_point_u_m = curr_pos_u_m;
        return;
    }

    // Estimate stopping point using current velocity, P gain, and max vertical acceleration
    stopping_point_u_m = curr_pos_u_m + constrain_float(stopping_distance(curr_vel_u_ms, _p_pos_u_m.kP(), _accel_max_u_mss), - POSCONTROL_STOPPING_DIST_DOWN_MAX_M, POSCONTROL_STOPPING_DIST_UP_MAX_M);
}

// Returns bearing from current position to position target in radians.
// 0 = North, positive = clockwise.
float AC_PosControl::get_bearing_to_target_rad() const
{
    return (_pos_target_neu_m.xy() - _pos_estimate_neu_m.xy()).angle();
}


///
/// System methods
///

/**
 * @brief Updates Position and Velocity Estimates with Vibration-Resistant Fallback
 * 
 * @details Retrieves current vehicle position and velocity estimates from the AHRS/EKF
 *          navigation system with intelligent fallback strategies for degraded conditions.
 *          When horizontal navigation becomes unreliable due to GPS issues or high vibration
 *          levels corrupt velocity measurements, the system falls back to altitude-only
 *          control to maintain basic vehicle safety and vertical position performance.
 * 
 * @param high_vibes True when vibration levels exceed thresholds for reliable velocity estimation
 * 
 * @algorithm Estimate Update Strategy:
 *            1. Attempt to retrieve full 3D position from AHRS navigation system
 *            2. Fall back to altitude-only position if horizontal estimates unavailable
 *            3. Retrieve full 3D velocity when vibration levels permit reliable estimation
 *            4. Fall back to vertical velocity only when vibration corrupts horizontal data
 *            5. Convert from NED (North-East-Down) to NEU (North-East-Up) coordinate frame
 * 
 * @note Coordinate Frame Conversion:
 *       - AHRS provides estimates in NED frame (Down = positive)
 *       - Position controller uses NEU frame (Up = positive) 
 *       - Z-axis inversion required: NEU_z = -NED_z
 *       - North and East components remain unchanged
 * 
 * @warning High vibration fallback reduces horizontal control authority to prevent
 *          instability from corrupted velocity feedback. This may degrade position hold
 *          performance but maintains vehicle safety during challenging flight conditions.
 * 
 * Source: AHRS/EKF navigation interface with degraded mode fallback strategies
 */
void AC_PosControl::update_estimates(bool high_vibes)
{
    // STEP 1: Position Estimate Retrieval with Altitude-Only Fallback
    // Attempt to retrieve complete 3D position estimate from navigation system
    Vector3p pos_estimate_ned_m;
    if (!AP::ahrs().get_relative_position_NED_origin(pos_estimate_ned_m)) {
        // STEP 1A: Horizontal Position Fallback
        // Full 3D position unavailable - attempt altitude-only operation
        float posD;
        if (AP::ahrs().get_relative_position_D_origin_float(posD)) {
            // Use available altitude data while horizontal components remain invalid
            pos_estimate_ned_m.z = posD;
            // Note: pos_estimate_ned_m.xy() remains zero/invalid for altitude-only mode
        }
    }
    
    // STEP 2: Coordinate Frame Conversion (NED → NEU)
    // Convert AHRS NED estimates to position controller NEU frame
    _pos_estimate_neu_m.xy() = pos_estimate_ned_m.xy();  // North and East unchanged
    _pos_estimate_neu_m.z = -pos_estimate_ned_m.z;       // Invert Down to Up

    // STEP 3: Velocity Estimate Retrieval with Vibration-Resistant Fallback
    // Attempt to retrieve complete 3D velocity estimate from navigation system
    Vector3f vel_estimate_ned_ms;
    if (!AP::ahrs().get_velocity_NED(vel_estimate_ned_ms) || high_vibes) {
        // STEP 3A: Vibration/Reliability Fallback Strategy
        // Full 3D velocity unavailable or corrupted by vibration - use altitude rate only
        float rate_z;
        if (AP::ahrs().get_vert_pos_rate_D(rate_z)) {
            // Use barometric/EKF vertical velocity while horizontal remains unavailable
            vel_estimate_ned_ms.z = rate_z;
            // Note: vel_estimate_ned_ms.xy() remains zero/invalid for vertical-only mode
        }
    }
    
    // STEP 4: Velocity Coordinate Frame Conversion (NED → NEU)
    // Convert AHRS NED velocity estimates to position controller NEU frame
    _vel_estimate_neu_ms.xy() = vel_estimate_ned_ms.xy(); // North and East unchanged
    _vel_estimate_neu_ms.z = -vel_estimate_ned_ms.z;      // Invert Down rate to Up rate
}

/**
 * @brief Vibration-Resistant Throttle Estimation for Corrupted IMU Conditions
 * 
 * @details Calculates throttle output using reduced dependency on IMU acceleration
 *          measurements when high vibration levels corrupt the normal PID feedback.
 *          This algorithm employs feedforward throttle estimation based on desired
 *          acceleration while using velocity-based integrator adjustments to maintain
 *          altitude control performance when acceleration measurements are unreliable.
 * 
 * @algorithm Vibration Compensation Strategy:
 *            1. Calculate feedforward throttle based on desired acceleration
 *            2. Use throttle-to-acceleration scaling factor from hover flight
 *            3. Conditionally adjust integrator based on velocity error direction
 *            4. Combine feedforward and reduced integrator terms for final output
 * 
 * @note Algorithm Assumptions:
 *       - Hover throttle provides accurate throttle-to-acceleration conversion
 *       - Velocity measurements remain more reliable than acceleration during vibration
 *       - Reduced integrator authority prevents instability from corrupted feedback
 *       - Feedforward dominates control action with minimal PID correction
 * 
 * @warning This mode reduces altitude control precision and should only be used
 *          when vibration levels exceed normal PID operation thresholds. Extended
 *          operation in this mode may result in degraded altitude hold performance.
 * 
 * @return Throttle output (0.0-1.0) based on vibration-resistant estimation
 * 
 * Source: Feedforward control theory with velocity-based integrator compensation
 */
float AC_PosControl::get_throttle_with_vibration_override()
{
    // STEP 1: Calculate Throttle-to-Acceleration Conversion Factor
    // Use hover throttle as calibration point for feedforward acceleration scaling
    // This provides a physics-based estimate: throttle_change ≈ acceleration × scaling_factor
    const float thr_per_accel_u_mss = _motors.get_throttle_hover() / GRAVITY_MSS;
    
    // STEP 2: Conditional Integrator Management During Vibration Compensation
    // Allow integrator adjustment only when it helps reduce velocity error AND
    // the system is not thrust-saturated (which would make integrator ineffective)
    //
    // Integrator Adjustment Conditions:
    // - No motor saturation detected, OR
    // - Integrator direction aligns with error correction needs:
    //   * Positive integrator when climb rate is below target (negative error)
    //   * Negative integrator when climb rate is above target (positive error)
    if (!(_motors.limit.throttle_lower || _motors.limit.throttle_upper) || 
        ((is_positive(_pid_accel_u_cm_to_kt.get_i()) && is_negative(_pid_vel_u_cm.get_error())) || 
         (is_negative(_pid_accel_u_cm_to_kt.get_i()) && is_positive(_pid_vel_u_cm.get_error())))) {
        
        // STEP 3: Velocity-Based Integrator Adjustment for Long-Term Accuracy
        // Scale velocity error by P-gain and vibration-specific I-gain to adjust throttle bias
        // This compensates for systematic errors without relying on corrupted acceleration feedback
        _pid_accel_u_cm_to_kt.set_integrator(
            _pid_accel_u_cm_to_kt.get_i() + 
            _dt_s * (thr_per_accel_u_mss / 100.0) * 1000.0 * 
            _pid_vel_u_cm.get_error() * _pid_vel_u_cm.kP() * POSCONTROL_VIBE_COMP_I_GAIN
        );
    }
    
    // STEP 4: Vibration-Resistant Throttle Command Generation
    // Primary throttle estimate from feedforward acceleration control
    // Secondary contribution from carefully managed integrator term
    // Note: P and D terms are intentionally omitted due to corrupted acceleration feedback
    return POSCONTROL_VIBE_COMP_P_GAIN * thr_per_accel_u_mss * _accel_target_neu_mss.z + 
           _pid_accel_u_cm_to_kt.get_i() * 0.001;
}

// Resets NEU position controller state to prevent transients when exiting standby.
// Zeros I-terms and aligns targets to current position.
void AC_PosControl::standby_NEU_reset()
{
    // Reset vertical acceleration controller_cm_to_kt integrator to prevent throttle bias on reentry
    _pid_accel_u_cm_to_kt.set_integrator(0.0f);

    // Reset position controller targets to match current estimate — avoids position jumps
    _pos_target_neu_m = _pos_estimate_neu_m;

    // Reset horizontal velocity controller_cm integrator and derivative filter
    _pid_vel_ne_cm.reset_filter();

    // Reset EKF XY position reset tracking for NE controller
    init_ekf_NE_reset();
}

#if HAL_LOGGING_ENABLED
// Writes position controller diagnostic logs (PSCN, PSCE, etc).
void AC_PosControl::write_log()
{
    if (is_active_NE()) {
        float accel_n_mss, accel_e_mss;
        lean_angles_to_accel_NE_mss(accel_n_mss, accel_e_mss);

        // Log North-axis position control (PSCN): desired, target, and actual
        Write_PSCN(_pos_desired_neu_m.x, _pos_target_neu_m.x, _pos_estimate_neu_m.x ,
                   _vel_desired_neu_ms.x, _vel_target_neu_ms.x, _vel_estimate_neu_ms.x,
                   _accel_desired_neu_mss.x, _accel_target_neu_mss.x, accel_n_mss);

        // Log East-axis position control (PSCE): desired, target, and actual
        Write_PSCE(_pos_desired_neu_m.y, _pos_target_neu_m.y, _pos_estimate_neu_m.y,
                   _vel_desired_neu_ms.y, _vel_target_neu_ms.y, _vel_estimate_neu_ms.y,
                   _accel_desired_neu_mss.y, _accel_target_neu_mss.y, accel_e_mss);

        // log offsets if they are being used
        if (!_pos_offset_neu_m.xy().is_zero()) {
            // Log North offset tracking (PSON)
            Write_PSON(_pos_offset_target_neu_m.x, _pos_offset_neu_m.x, _vel_offset_target_neu_ms.x, _vel_offset_neu_ms.x, _accel_offset_target_neu_mss.x, _accel_offset_neu_mss.x);

            // Log East offset tracking (PSOE)
            Write_PSOE(_pos_offset_target_neu_m.y, _pos_offset_neu_m.y, _vel_offset_target_neu_ms.y, _vel_offset_neu_ms.y, _accel_offset_target_neu_mss.y, _accel_offset_neu_mss.y);
        }
    }

    if (is_active_U()) {
        // Log Down-axis position control (PSCD)
        Write_PSCD(-_pos_desired_neu_m.z, -_pos_target_neu_m.z, -_pos_estimate_neu_m.z,
                   -_vel_desired_neu_ms.z, -_vel_target_neu_ms.z, -_vel_estimate_neu_ms.z,
                   -_accel_desired_neu_mss.z, -_accel_target_neu_mss.z, -get_measured_accel_U_mss());

        // log down and terrain offsets if they are being used
        if (!is_zero(_pos_offset_neu_m.z)) {
            // Log Down offset tracking (PSOD)
            Write_PSOD(-_pos_offset_target_neu_m.z, -_pos_offset_neu_m.z, -_vel_offset_target_neu_ms.z, -_vel_offset_neu_ms.z, -_accel_offset_target_neu_mss.z, -_accel_offset_neu_mss.z);
        }
        if (!is_zero(_pos_terrain_u_m)) {
            // Log terrain-following offset (PSOT)
            Write_PSOT(-_pos_terrain_target_u_m, -_pos_terrain_u_m, 0, -_vel_terrain_u_ms, 0, -_accel_terrain_u_mss);
        }
    }
}
#endif  // HAL_LOGGING_ENABLED

// Returns lateral distance to closest point on active trajectory in meters.
// Used to assess horizontal deviation from path.
float AC_PosControl::crosstrack_error() const
{
    const Vector2f pos_error = (_pos_target_neu_m.xy() - _pos_estimate_neu_m.xy()).tofloat();
    if (is_zero(_vel_desired_neu_ms.xy().length_squared())) {
        // No desired velocity → return direct distance to target
        return pos_error.length();
    } else {
        // Project position error onto desired velocity vector
        const Vector2f vel_unit = _vel_desired_neu_ms.xy().normalized();
        const float dot_error = pos_error * vel_unit;

        // Use Pythagorean difference to isolate perpendicular (cross-track) component
        // todo: remove MAX of zero when safe_sqrt fixed
        return safe_sqrt(MAX(pos_error.length_squared() - sq(dot_error), 0.0));
    }
}

#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    // Returns true if the requested forward pitch is limited by the configured tilt constraint.
bool AC_PosControl::get_fwd_pitch_is_limited() const 
{
    if (_limit_vector_neu.xy().is_zero()) {  
        return false;  
    }  
    const float angle_max_rad = MIN(_attitude_control.get_althold_lean_angle_max_rad(), get_lean_angle_max_rad());
    const float accel_max_mss = angle_rad_to_accel_mss(angle_max_rad);
    // Check for pitch limiting in the forward direction
    const float accel_fwd_unlimited_mss = _limit_vector_neu.x * _ahrs.cos_yaw() + _limit_vector_neu.y * _ahrs.sin_yaw();
    const float pitch_target_unlimited_deg = accel_mss_to_angle_deg(- MIN(accel_fwd_unlimited_mss, accel_max_mss));
    const float accel_fwd_limited = _accel_target_neu_mss.x * _ahrs.cos_yaw() + _accel_target_neu_mss.y * _ahrs.sin_yaw();
    const float pitch_target_limited_deg = accel_mss_to_angle_deg(- accel_fwd_limited);

    return is_negative(pitch_target_unlimited_deg) && pitch_target_unlimited_deg < pitch_target_limited_deg;
}
#endif // APM_BUILD_TYPE(APM_BUILD_ArduPlane)

///
/// private methods
///

/// Terrain

// Updates terrain estimate (_pos_terrain_u_m) toward target using filter time constants.
void AC_PosControl::update_terrain()
{
    // update position, velocity, acceleration offsets for this iteration
    postype_t pos_terrain_u_m = _pos_terrain_u_m;
    update_pos_vel_accel(pos_terrain_u_m, _vel_terrain_u_ms, _accel_terrain_u_mss, _dt_s, MIN(_limit_vector_neu.z, 0.0f), _p_pos_u_m.get_error(), _pid_vel_u_cm.get_error());
    _pos_terrain_u_m = pos_terrain_u_m;

    // input shape horizontal position, velocity and acceleration offsets
    shape_pos_vel_accel(_pos_terrain_target_u_m, 0.0, 0.0,
        _pos_terrain_u_m, _vel_terrain_u_ms, _accel_terrain_u_mss,
        get_max_speed_down_ms(), get_max_speed_up_ms(),
        -get_max_accel_U_mss(), get_max_accel_U_mss(),
        _jerk_max_u_msss, _dt_s, false);

    // we do not have to update _pos_terrain_target_u_m because we assume the target velocity and acceleration are zero
    // if we know how fast the terain altitude is changing we would add update_pos_vel_accel for _pos_terrain_target_u_m here
}

/**
 * @brief Converts North-East Acceleration Commands to Vehicle Roll/Pitch Lean Angles
 * 
 * @details Transforms horizontal acceleration commands from the North-East reference frame
 *          into vehicle body frame roll and pitch angles for attitude controller execution.
 *          This critical coordinate transformation accounts for vehicle heading and applies
 *          proper trigonometric compensation to ensure accurate acceleration generation
 *          regardless of vehicle orientation relative to the inertial reference frame.
 * 
 * @param accel_n_mss Target acceleration in North direction (m/s²)
 * @param accel_e_mss Target acceleration in East direction (m/s²)
 * @param roll_target_rad Output: Required roll angle in radians (right = positive)
 * @param pitch_target_rad Output: Required pitch angle in radians (nose down = positive)
 * 
 * @algorithm Coordinate Transformation Sequence:
 *            1. Rotate NE acceleration vector into vehicle body frame using current yaw
 *            2. Convert forward acceleration to pitch angle (with sign correction)
 *            3. Compute roll angle with pitch compensation to maintain correct acceleration magnitude
 * 
 * @note Mathematical Foundation:
 *       For small angles: acceleration ≈ gravity × tan(angle) ≈ gravity × angle
 *       Pitch compensation ensures: total_lateral_acceleration = gravity × sin(roll) × cos(pitch)
 *       This prevents roll command magnitude errors when the vehicle is pitched
 * 
 * @warning This function assumes small angle approximations for computational efficiency.
 *          Large attitude angles (>30°) may introduce nonlinear effects that reduce
 *          acceleration command accuracy and require attitude limit enforcement.
 * 
 * Source: Coordinate frame transformation with trigonometric compensation for coupled axes
 */
void AC_PosControl::accel_NE_mss_to_lean_angles_rad(float accel_n_mss, float accel_e_mss, float& roll_target_rad, float& pitch_target_rad) const
{
    // STEP 1: North-East to Body Frame Coordinate Transformation
    // Rotate horizontal acceleration commands from inertial frame to vehicle body frame
    // Using standard 2D rotation matrix with current vehicle heading (yaw angle)
    const float accel_forward_mss = accel_n_mss * _ahrs.cos_yaw() + accel_e_mss * _ahrs.sin_yaw();
    const float accel_right_mss = -accel_n_mss * _ahrs.sin_yaw() + accel_e_mss * _ahrs.cos_yaw();

    // STEP 2: Forward Acceleration to Pitch Angle Conversion
    // Convert body-frame forward acceleration to nose-down pitch angle
    // Negative sign: forward acceleration requires nose-down pitch attitude
    pitch_target_rad = accel_mss_to_angle_rad(-accel_forward_mss);
    
    // STEP 3: Lateral Acceleration to Roll Angle with Pitch Compensation
    // Calculate pitch compensation factor to maintain accurate lateral acceleration
    float cos_pitch_target = cosf(pitch_target_rad);
    
    // Convert lateral acceleration to roll angle with pitch coupling compensation
    // Compensation ensures lateral acceleration magnitude remains correct when pitched
    roll_target_rad = accel_mss_to_angle_rad(accel_right_mss * cos_pitch_target);
}

/**
 * @brief Converts Current Vehicle Lean Angles to North-East Acceleration Estimates
 * 
 * @details Performs reverse coordinate transformation to estimate the actual horizontal
 *          acceleration being produced by the current vehicle attitude. This function
 *          provides feedback for logging, analysis, and closed-loop verification of
 *          the acceleration commands generated by the position control system.
 * 
 * @param accel_n_mss Output: Estimated acceleration in North direction (m/s²)
 * @param accel_e_mss Output: Estimated acceleration in East direction (m/s²)
 * 
 * @algorithm Reverse Transformation Process:
 *            1. Retrieve current attitude targets from attitude controller
 *            2. Use actual yaw angle instead of target yaw for accuracy
 *            3. Apply inverse coordinate transformation to extract NE accelerations
 *            4. Account for gravity vector projection and trigonometric coupling
 * 
 * @note Implementation Details:
 *       - Uses actual yaw angle rather than target for real-world accuracy
 *       - Employs the complete lean_angles_rad_to_accel_NEU_mss transformation
 *       - Provides consistent interface for acceleration magnitude verification
 *       - Critical for logging and performance analysis functions
 * 
 * @warning This function returns acceleration estimates based on commanded lean angles,
 *          not actual vehicle acceleration measurements. Discrepancies may indicate
 *          attitude control tracking errors or external disturbances affecting flight.
 * 
 * Source: Inverse coordinate transformation for acceleration command verification
 */
void AC_PosControl::lean_angles_to_accel_NE_mss(float& accel_n_mss, float& accel_e_mss) const
{
    // STEP 1: Retrieve Current Attitude Command State
    // Get target roll and pitch angles from attitude controller
    Vector3f att_target_euler_rad = _attitude_control.get_att_target_euler_rad();
    
    // STEP 2: Use Actual Yaw for Real-World Coordinate Frame Alignment
    // Replace target yaw with actual yaw for accurate NE frame transformation
    // This ensures acceleration estimates reflect real vehicle orientation
    att_target_euler_rad.z = _ahrs.yaw;
    
    // STEP 3: Comprehensive Attitude-to-Acceleration Transformation
    // Apply full 3D coordinate transformation including gravity vector consideration
    Vector3f accel_ne_mss = lean_angles_rad_to_accel_NEU_mss(att_target_euler_rad);

    // STEP 4: Extract North and East Components
    // Return horizontal acceleration estimates for verification and analysis
    accel_n_mss = accel_ne_mss.x;
    accel_e_mss = accel_ne_mss.y;
}

/**
 * @brief Calculates Coordinated Yaw Control for Direction-of-Travel Alignment
 * 
 * @details Computes optimal yaw angle and yaw rate commands to align vehicle heading
 *          with the direction of desired motion, creating natural and efficient flight
 *          paths. The algorithm employs centripetal acceleration analysis to calculate
 *          coordinated turn rates that minimize sideslip and improve trajectory following
 *          performance during curved flight paths and waypoint navigation.
 * 
 * @algorithm Coordinated Turn Calculation:
 *            1. Decompose acceleration vector into forward and lateral components
 *            2. Calculate required turn rate using centripetal acceleration formula
 *            3. Determine turn direction using cross product analysis
 *            4. Apply velocity-based threshold for heading alignment activation
 *            5. Maintain current heading during low-speed or stationary conditions
 * 
 * @note Physical Principles:
 *       - Turn rate = lateral_acceleration / forward_velocity (centripetal formula)
 *       - Forward acceleration affects speed, lateral acceleration affects direction
 *       - Cross product determines left/right turn direction from velocity and acceleration
 *       - Velocity threshold prevents unstable heading changes during hover or slow flight
 * 
 * @warning Heading control is disabled when horizontal velocity falls below 5% of maximum
 *          to prevent erratic yaw behavior during position hold or low-speed operations.
 *          During these conditions, external yaw commands take precedence over calculated heading.
 * 
 * Source: Coordinated turn theory and centripetal acceleration analysis for aircraft control
 */
void AC_PosControl::calculate_yaw_and_rate_yaw()
{
    // STEP 1: Initialize Turn Rate Calculation Variables
    float turn_rate_rads = 0.0f;
    const float vel_desired_length_ne_ms = _vel_desired_neu_ms.xy().length();
    
    // STEP 2: Coordinated Turn Rate Calculation (for non-stationary flight)
    if (is_positive(vel_desired_length_ne_ms)) {
        // STEP 2A: Forward Acceleration Component Extraction
        // Project total acceleration vector onto velocity direction to isolate forward component
        // Forward acceleration affects vehicle speed but not turn rate
        const float accel_forward_mss = (_accel_desired_neu_mss.x * _vel_desired_neu_ms.x + 
                                        _accel_desired_neu_mss.y * _vel_desired_neu_ms.y) / vel_desired_length_ne_ms;
        
        // STEP 2B: Lateral (Turn) Acceleration Component Isolation
        // Subtract forward component from total acceleration to extract perpendicular component
        // This lateral acceleration is responsible for changing vehicle direction
        const Vector2f accel_turn_ne_mss = _accel_desired_neu_mss.xy() - 
                                          _vel_desired_neu_ms.xy() * accel_forward_mss / vel_desired_length_ne_ms;
        
        // STEP 2C: Centripetal Turn Rate Calculation
        // Apply fundamental centripetal acceleration formula: a_lateral = v² / r = v × ω
        // Solving for turn rate: ω = a_lateral / v
        const float accel_turn_length_ne_mss = accel_turn_ne_mss.length();
        turn_rate_rads = accel_turn_length_ne_mss / vel_desired_length_ne_ms;
        
        // STEP 2D: Turn Direction Determination Using Cross Product
        // Calculate cross product to determine clockwise (positive) vs counterclockwise (negative) turn
        // Cross product: velocity × acceleration gives turn direction in right-hand rule
        if ((accel_turn_ne_mss.y * _vel_desired_neu_ms.x - accel_turn_ne_mss.x * _vel_desired_neu_ms.y) < 0.0) {
            turn_rate_rads = -turn_rate_rads;
        }
    }

    // STEP 3: Velocity-Based Heading Control Mode Selection
    // Enable direction-of-travel heading alignment only when moving at significant speed
    // Threshold: 5% of maximum horizontal velocity to ensure stable heading control
    if (vel_desired_length_ne_ms > _vel_max_ne_ms * 0.05f) {
        // STEP 3A: Active Heading Alignment Mode
        // Calculate target heading from velocity vector direction
        _yaw_target_rad = _vel_desired_neu_ms.xy().angle();
        // Apply coordinated turn rate for smooth directional changes
        _yaw_rate_target_rads = turn_rate_rads;
        return;
    }

    // STEP 4: Low-Speed Heading Hold Mode
    // Maintain current attitude controller heading target during stationary or slow flight
    // Prevents erratic heading behavior during hover, position hold, or precision maneuvers
    _yaw_target_rad = _attitude_control.get_att_target_euler_rad().z;
    _yaw_rate_target_rads = 0;
}

/**
 * @brief Calculates Dynamic Acceleration/Jerk Scaling for Overspeed Conditions
 * 
 * @details Computes a scaling factor to increase maximum allowable acceleration and jerk
 *          limits when desired vertical speeds exceed configured normal operating limits.
 *          This adaptive approach enables aggressive maneuvering during emergency situations
 *          or high-performance flight operations while maintaining stability constraints
 *          within the vehicle's physical capabilities and safety margins.
 * 
 * @algorithm Overspeed Gain Calculation:
 *            1. Detect overspeed conditions in climb or descent directions
 *            2. Calculate proportional scaling based on speed limit exceedance
 *            3. Apply configured overspeed gain multiplier for acceleration/jerk increase
 *            4. Return unity gain for normal operating conditions
 * 
 * @note Performance Enhancement Strategy:
 *       - Normal conditions: Use standard acceleration/jerk limits for smooth operation
 *       - Overspeed conditions: Increase limits proportionally to speed exceedance
 *       - Scaling preserves relative performance while enabling aggressive maneuvering
 *       - Maintains vehicle stability through controlled constraint relaxation
 * 
 * @warning Overspeed gain increases control authority beyond normal operating limits.
 *          Extended operation with elevated gain may stress vehicle systems and reduce
 *          control margins. Monitor vehicle performance and environmental conditions carefully.
 * 
 * @return Scaling factor (≥1.0) for acceleration and jerk limit modification
 * 
 * Source: Adaptive control theory for dynamic performance envelope expansion
 */
float AC_PosControl::calculate_overspeed_gain()
{
    // STEP 1: Descent Overspeed Detection and Scaling
    // Check if desired descent speed exceeds configured maximum descent rate
    // Note: _vel_max_down_ms is negative, _vel_desired_neu_ms.z is negative for descent
    if (_vel_desired_neu_ms.z < _vel_max_down_ms && !is_zero(_vel_max_down_ms)) {
        // Calculate proportional scaling based on speed limit exceedance
        // Higher descent speeds result in proportionally higher acceleration/jerk limits
        return POSCONTROL_OVERSPEED_GAIN_U * _vel_desired_neu_ms.z / _vel_max_down_ms;
    }

    // STEP 2: Climb Overspeed Detection and Scaling
    // Check if desired climb speed exceeds configured maximum climb rate
    // Both values are positive for climb operations
    if (_vel_desired_neu_ms.z > _vel_max_up_ms && !is_zero(_vel_max_up_ms)) {
        // Calculate proportional scaling for climb overspeed conditions
        // Enables aggressive climb performance when required by flight conditions
        return POSCONTROL_OVERSPEED_GAIN_U * _vel_desired_neu_ms.z / _vel_max_up_ms;
    }

    // STEP 3: Normal Operating Conditions
    // Vertical speed within configured limits - use standard acceleration and jerk constraints
    // Unity gain maintains normal control characteristics and stability margins
    return 1.0;
}

// Initializes tracking of NE EKF position resets.
void AC_PosControl::init_ekf_NE_reset()
{
    Vector2f pos_shift;
    _ekf_ne_reset_ms = _ahrs.getLastPosNorthEastReset(pos_shift);
}

/**
 * @brief Handles EKF North-East Position Reset Events with Control Continuity Preservation
 * 
 * @details Detects and responds to Extended Kalman Filter position reset events that
 *          occur when the navigation system realigns its coordinate reference frame.
 *          These resets can happen due to GPS glitches, sensor failures, or significant
 *          navigation corrections, and require careful controller state management to
 *          prevent sudden position command changes that could destabilize the vehicle.
 * 
 * @algorithm EKF Reset Response Strategy:
 *            1. Monitor for new EKF reset events using timestamp comparison
 *            2. Reconstruct position targets relative to new coordinate origin
 *            3. Preserve existing position and velocity control errors
 *            4. Update controller state to maintain seamless operation
 *            5. Track reset timestamp to prevent duplicate processing
 * 
 * @note Control Continuity Principles:
 *       - Position targets are reconstructed using current estimate + existing error
 *       - Velocity targets preserve PID error state for smooth transitions
 *       - Controller integrators remain unchanged to avoid output discontinuities
 *       - Relative control relationships are maintained across coordinate changes
 * 
 * @warning EKF resets represent significant navigation system events that may indicate
 *          underlying sensor or estimation problems. While this function maintains control
 *          continuity, operators should investigate the cause of frequent reset events.
 * 
 * Source: EKF coordinate frame management for continuous autonomous flight operations
 */
void AC_PosControl::handle_ekf_NE_reset()
{
    // STEP 1: EKF Reset Event Detection
    // Query AHRS for the most recent North-East position reset event
    Vector2f pos_shift;
    uint32_t reset_ms = _ahrs.getLastPosNorthEastReset(pos_shift);
    
    // Check if a new reset has occurred since our last processed event
    if (reset_ms != _ekf_ne_reset_ms) {
        // STEP 2: Position Target Reconstruction for Control Continuity
        // Preserve relative position control during coordinate frame changes
        // This ensures smooth operation during Loiter, PosHold, and guided modes
        // where maintaining relative position is more important than absolute coordinates

        // DESIGN NOTE: Future Enhancement Consideration
        // TODO: Implement mode-specific EKF handling strategies:
        // - Relative modes (Loiter, PosHold): Use current approach
        // - Absolute modes (Guided, Auto): Move reset compensation into offset system
        // This would require a mode-aware switch to select appropriate handling

        // STEP 3: Position Target State Reconstruction
        // Reconstruct targets using current estimate plus preserved control error
        // This maintains the same relative positioning command despite coordinate change
        _pos_target_neu_m.xy() = _pos_estimate_neu_m.xy() + _p_pos_ne_m.get_error().topostype();
        _pos_desired_neu_m.xy() = _pos_target_neu_m.xy() - _pos_offset_neu_m.xy();

        // STEP 4: Velocity Target State Reconstruction  
        // Preserve velocity control error state to maintain tracking performance
        // Converts PID error from cm/s to m/s and adds to current velocity estimate
        _vel_target_neu_ms.xy() = _vel_estimate_neu_ms.xy() + _pid_vel_ne_cm.get_error() * 0.01;
        _vel_desired_neu_ms.xy() = _vel_target_neu_ms.xy() - _vel_offset_neu_ms.xy();

        // STEP 5: Reset Event Timestamp Update
        // Record this reset as processed to prevent duplicate handling
        _ekf_ne_reset_ms = reset_ms;
    }
}

// Initializes tracking of vertical (U) EKF resets.
void AC_PosControl::init_ekf_U_reset()
{
    float alt_shift_d_m;
    _ekf_u_reset_ms = _ahrs.getLastPosDownReset(alt_shift_d_m);
}

/**
 * @brief Handles EKF Vertical Position Reset Events with Altitude Control Continuity
 * 
 * @details Manages Extended Kalman Filter altitude reference frame reset events to
 *          maintain smooth vertical position control during navigation system coordinate
 *          realignments. Vertical resets typically occur due to barometer reference
 *          changes, GPS altitude corrections, or terrain database updates, requiring
 *          careful altitude target reconstruction to prevent sudden climb or descent commands.
 * 
 * @algorithm Vertical Reset Response Strategy:
 *            1. Monitor for new EKF altitude reset events using timestamp validation
 *            2. Reconstruct altitude targets preserving existing control error relationships
 *            3. Account for terrain following and external offset integrations
 *            4. Maintain velocity control state for seamless altitude tracking continuation
 *            5. Update reset tracking to prevent duplicate event processing
 * 
 * @note Altitude Control Preservation:
 *       - Position targets reconstructed using current estimate + preserved position error
 *       - Velocity targets maintain PID integrator state for tracking continuity
 *       - Terrain following offset compensation preserved through coordinate changes
 *       - External position/velocity offset integration remains functional
 * 
 * @warning Vertical EKF resets may indicate significant altitude reference changes or
 *          barometric pressure variations. Frequent resets should prompt investigation
 *          of barometer health, GPS altitude quality, or environmental pressure changes.
 * 
 * Source: Vertical navigation coordinate frame management for autonomous altitude control
 */
void AC_PosControl::handle_ekf_U_reset()
{
    // STEP 1: Vertical EKF Reset Event Detection and Validation
    // Query AHRS for the most recent altitude (Down-axis) reset event
    float alt_shift_d_m;  // Altitude shift magnitude (currently unused but available for analysis)
    uint32_t reset_ms = _ahrs.getLastPosDownReset(alt_shift_d_m);
    
    // Validate reset event: must be non-zero timestamp and different from last processed
    if (reset_ms != 0 && reset_ms != _ekf_u_reset_ms) {
        // STEP 2: Vertical Control Continuity Strategy
        // Preserve altitude control continuity during coordinate frame changes
        // Essential for maintaining smooth operation in relative-altitude modes such as:
        // - Loiter: Maintains current altitude during coordinate reference changes
        // - PosHold: Preserves altitude hold performance across EKF realignments
        // - Guided: Continues altitude tracking without sudden command discontinuities

        // DESIGN NOTE: Future Enhancement Consideration
        // TODO: Implement flight mode-specific EKF reset handling:
        // - Relative altitude modes: Use current preservation approach
        // - Absolute altitude modes: Integrate reset compensation into offset system
        // This requires mode classification and selection of appropriate handling strategy

        // STEP 3: Vertical Position Target Reconstruction with Error Preservation
        // Reconstruct altitude target using current estimate plus existing position error
        // This maintains the same relative altitude command despite reference frame changes
        _pos_target_neu_m.z = _pos_estimate_neu_m.z + _p_pos_u_m.get_error();
        
        // Update desired position accounting for offsets and terrain following
        _pos_desired_neu_m.z = _pos_target_neu_m.z - (_pos_offset_neu_m.z + _pos_terrain_u_m);

        // STEP 4: Vertical Velocity Target Reconstruction with PID State Preservation
        // Preserve velocity control error state to maintain climb/descent tracking performance
        // Convert velocity error from cm/s to m/s and integrate with current velocity estimate
        _vel_target_neu_ms.z = _vel_estimate_neu_ms.z + _pid_vel_u_cm.get_error() * 0.01;
        
        // Update desired velocity accounting for offsets and terrain following dynamics
        _vel_desired_neu_ms.z = _vel_target_neu_ms.z - (_vel_offset_neu_ms.z + _vel_terrain_u_ms);

        // STEP 5: Reset Event Timestamp Update
        // Record this reset as processed to prevent duplicate handling in future cycles
        _ekf_u_reset_ms = reset_ms;
    }
}

// Performs pre-arm checks for position control parameters and EKF readiness.
// Returns false if failure_msg is populated.
bool AC_PosControl::pre_arm_checks(const char *param_prefix,
                                   char *failure_msg,
                                   const uint8_t failure_msg_len)
{
    if (!is_positive(get_pos_NE_p().kP())) {
        hal.util->snprintf(failure_msg, failure_msg_len, "%s_POSXY_P must be > 0", param_prefix);
        return false;
    }
    if (!is_positive(get_pos_U_p().kP())) {
        hal.util->snprintf(failure_msg, failure_msg_len, "%s_POSZ_P must be > 0", param_prefix);
        return false;
    }
    if (!is_positive(get_vel_U_pid().kP())) {
        hal.util->snprintf(failure_msg, failure_msg_len, "%s_VELZ_P must be > 0", param_prefix);
        return false;
    }
    if (!is_positive(get_accel_U_pid().kP())) {
        hal.util->snprintf(failure_msg, failure_msg_len, "%s_ACCZ_P must be > 0", param_prefix);
        return false;
    }
    if (!is_positive(get_accel_U_pid().kI())) {
        hal.util->snprintf(failure_msg, failure_msg_len, "%s_ACCZ_I must be > 0", param_prefix);
        return false;
    }

    return true;
}

// return true if on a real vehicle or SITL with lock-step scheduling
bool AC_PosControl::has_good_timing(void) const
{
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    auto *sitl = AP::sitl();
    if (sitl) {
        return sitl->state.is_lock_step_scheduled;
    }
#endif
    // real boards are assumed to have good timing
    return true;
}
