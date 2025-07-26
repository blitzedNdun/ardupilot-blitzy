/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include <AP_Param/AP_Param.h>
#include "transition.h"
#include <AP_Logger/LogStructure.h>

class QuadPlane;
class AP_MotorsMulticopter;
class Tiltrotor_Transition;

/**
 * @brief Tiltrotor motor control system for hybrid VTOL aircraft
 * 
 * @details The Tiltrotor class provides comprehensive control and management of tilting motor
 *          mechanisms for quadplane aircraft. It handles both continuous tilt servos and binary
 *          tilt systems, managing the transition between vertical takeoff/landing and forward
 *          flight configurations. The system supports multiple tilt types including continuous
 *          servo control, binary mechanisms, vectored yaw control, and bicopter configurations.
 *          
 *          Key responsibilities include:
 *          - Motor tilt angle control with configurable slew rates
 *          - Thrust vectoring compensation during transitions
 *          - Safety monitoring of tilt angle limits and mechanical constraints
 *          - Integration with QuadPlane transition state management
 *          - Yaw control coordination during tilt operations
 *          
 *          The tiltrotor system operates at the flight controller's main loop rate and integrates
 *          closely with the motor mixing and attitude control systems to provide smooth transitions
 *          between flight modes while maintaining vehicle stability and control authority.
 * 
 * @note This system is safety-critical and requires proper calibration of tilt angle limits
 * @warning Incorrect tilt configuration can result in loss of control or vehicle damage
 */
class Tiltrotor
{
friend class QuadPlane;
friend class Plane;
friend class Tiltrotor_Transition;
public:

    /**
     * @brief Construct a new Tiltrotor control system
     * 
     * @details Initializes the tiltrotor control system with references to the parent quadplane
     *          and motor control systems. Sets up initial state variables and prepares for
     *          configuration through the parameter system.
     * 
     * @param[in] _quadplane Reference to the parent QuadPlane instance
     * @param[in] _motors Reference to the multicopter motor control system
     * 
     * @note Constructor only initializes references - call setup() to complete initialization
     */
    Tiltrotor(QuadPlane& _quadplane, AP_MotorsMulticopter*& _motors);

    /**
     * @brief Check if tiltrotor system is enabled and ready for operation
     * 
     * @details Returns true when both the enable parameter is set and the system has completed
     *          its initialization sequence. This is used throughout the codebase to conditionally
     *          execute tiltrotor-specific functionality.
     * 
     * @return true if tiltrotor system is enabled and setup is complete, false otherwise
     * 
     * @note This method should be checked before calling any tiltrotor control functions
     */
    bool enabled() const { return (enable > 0) && setup_complete;}

    /**
     * @brief Initialize and configure the tiltrotor control system
     * 
     * @details Performs complete initialization of the tiltrotor system including:
     *          - Parameter validation and range checking
     *          - Motor mask configuration and validation
     *          - Servo output channel assignment
     *          - Safety limit verification
     *          - Transition controller setup if required
     *          
     *          This method must be called during vehicle initialization before the tiltrotor
     *          system can be used. It sets the setup_complete flag upon successful completion.
     * 
     * @warning Improper setup can result in loss of control - verify all parameters before flight
     */
    void setup();

    /**
     * @brief Command tiltrotor motors to specific tilt angle with rate limiting
     * 
     * @details Moves tiltrotor motors to the specified angle while respecting maximum slew rate
     *          limits. The actual movement is rate-limited based on max_rate_up_dps and
     *          max_rate_down_dps parameters to prevent mechanical stress and maintain control.
     * 
     * @param[in] tilt Target tilt angle in degrees (0 = vertical, 90 = forward)
     * 
     * @note Called at main loop rate - actual angle change is limited by configured slew rates
     * @warning Exceeding mechanical limits can damage servos or airframe structure
     */
    void slew(float tilt);
    
    /**
     * @brief Command binary tiltrotor to forward or vertical position
     * 
     * @details Controls binary tiltrotor mechanisms that have only two positions - fully
     *          vertical and fully forward. Used for simple on/off tilt mechanisms without
     *          intermediate positioning capability.
     * 
     * @param[in] forward true to command forward position, false for vertical position
     * 
     * @note Only applicable when type parameter is set to TILT_TYPE_BINARY
     */
    void binary_slew(bool forward);
    
    /**
     * @brief Main update function for tiltrotor control system
     * 
     * @details Primary update method called at main loop rate to manage tiltrotor operations.
     *          Dispatches to appropriate update functions based on the configured tilt type
     *          and handles common state management tasks.
     * 
     * @note Called at flight controller main loop rate (typically 400Hz)
     */
    void update();
    
    /**
     * @brief Update function for continuous tiltrotor servo control
     * 
     * @details Handles smooth servo-based tilt control with configurable slew rates.
     *          Manages angle interpolation, rate limiting, and servo output generation
     *          for continuous tiltrotor mechanisms.
     * 
     * @note Only called when type parameter is TILT_TYPE_CONTINUOUS
     */
    void continuous_update();
    
    /**
     * @brief Update function for binary tiltrotor mechanisms
     * 
     * @details Manages binary (on/off) tiltrotor control where motors can only be
     *          positioned fully vertical or fully forward with no intermediate positions.
     * 
     * @note Only called when type parameter is TILT_TYPE_BINARY
     */
    void binary_update();
    /**
     * @brief Apply thrust vectoring control for yaw authority
     * 
     * @details Implements thrust vectoring by differentially tilting motors to provide yaw
     *          control authority during forward flight. Used when type is TILT_TYPE_VECTORED_YAW
     *          to maintain yaw control when traditional control surfaces are ineffective.
     * 
     * @note Only applicable for vectored yaw tiltrotor configurations
     * @warning Excessive vectoring can reduce forward thrust and affect flight performance
     */
    void vectoring();
    
    /**
     * @brief Generate motor outputs for bicopter tiltrotor configuration
     * 
     * @details Manages motor output mixing for bicopter tiltrotors where two tilting motors
     *          provide both lift and forward propulsion. Handles the complex mixing required
     *          to coordinate tilt angle with motor thrust for stable flight.
     * 
     * @note Only called when type parameter is TILT_TYPE_BICOPTER
     */
    void bicopter_output();
    
    /**
     * @brief Apply tilt angle compensation to motor thrust values
     * 
     * @details Compensates motor thrust based on current tilt angle to maintain desired total
     *          thrust vector. Uses separate multipliers for tilted and non-tilted motors to
     *          account for the geometric changes in thrust direction.
     * 
     * @param[in,out] thrust Array of motor thrust values to be compensated
     * @param[in] num_motors Number of motors in the thrust array
     * @param[in] non_tilted_mul Thrust multiplier for non-tilting motors
     * @param[in] tilted_mul Thrust multiplier for tilting motors
     * 
     * @note This is critical for maintaining altitude during tilt transitions
     */
    void tilt_compensate_angle(float *thrust, uint8_t num_motors, float non_tilted_mul, float tilted_mul);
    
    /**
     * @brief Standard tilt compensation using current tilt angle
     * 
     * @details Simplified version of tilt_compensate_angle that uses the current tilt angle
     *          to automatically calculate appropriate compensation multipliers based on
     *          trigonometric relationships.
     * 
     * @param[in,out] thrust Array of motor thrust values to be compensated
     * @param[in] num_motors Number of motors in the thrust array
     * 
     * @note Preferred method for most tilt compensation operations
     */
    void tilt_compensate(float *thrust, uint8_t num_motors);
    
    /**
     * @brief Check if current tilt angle exceeds configured maximum
     * 
     * @details Safety check to determine if the current tilt angle has exceeded the
     *          configured maximum limit (max_angle_deg parameter). Used to prevent
     *          mechanical damage and maintain flight envelope constraints.
     * 
     * @return true if current tilt angle exceeds maximum configured angle, false otherwise
     * 
     * @warning Exceeding maximum tilt angle can result in loss of VTOL capability
     */
    bool tilt_over_max_angle(void) const;

    /**
     * @brief Check if a specific motor is configured for tilting
     * 
     * @details Queries the tilt_mask parameter to determine if the specified motor index
     *          is configured as a tilting motor. Used throughout the system to apply
     *          tilt-specific control logic only to motors that actually tilt.
     * 
     * @param[in] motor Motor index to check (0-based indexing)
     * 
     * @return true if the specified motor is configured for tilting, false otherwise
     * 
     * @note Motor indexing follows AP_Motors convention
     */
    bool is_motor_tilting(uint8_t motor) const {
        return tilt_mask.get() & (1U<<motor);
    }

    /**
     * @brief Check if all tilting motors are in fully forward position
     * 
     * @details Determines if all tilting motors have reached the fully forward flight
     *          configuration. This is used to verify transition completion and enable
     *          forward flight control modes.
     * 
     * @return true if all tilting motors are at maximum forward tilt angle, false otherwise
     * 
     * @note Critical for transition state management and flight mode logic
     */
    bool fully_fwd() const;
    
    /**
     * @brief Check if all tilting motors are in fully vertical position
     * 
     * @details Determines if all tilting motors are positioned for vertical flight (hover).
     *          Used to verify VTOL capability and transition state management.
     * 
     * @return true if all tilting motors are at vertical (0 degree) position, false otherwise
     * 
     * @note Essential for VTOL mode operation and landing sequences
     */
    bool fully_up() const;
    
    /**
     * @brief Calculate maximum allowable tilt angle change for current conditions
     * 
     * @details Computes the maximum safe tilt angle change based on current flight conditions,
     *          configured slew rates, and optional flap angle constraints. Used for smooth
     *          transition planning and safety limit enforcement.
     * 
     * @param[in] up true if tilting towards vertical, false if tilting towards forward
     * @param[in] in_flap_range true to consider flap angle limitations, false to ignore
     * 
     * @return Maximum safe tilt angle change in degrees for this update cycle
     * 
     * @note Considers both mechanical limits and aerodynamic constraints
     */
    float tilt_max_change(bool up, bool in_flap_range = false) const;
    
    /**
     * @brief Get the tilt angle that represents fully forward flight configuration
     * 
     * @details Returns the tilt angle (in degrees) that represents the fully forward
     *          flight position. This may be less than 90 degrees depending on aircraft
     *          configuration and aerodynamic requirements.
     * 
     * @return Fully forward tilt angle in degrees
     * 
     * @note Value is determined by max_angle_deg parameter and aircraft configuration
     */
    float get_fully_forward_tilt() const;
    
    /**
     * @brief Get the optimal tilt angle for forward flight operations
     * 
     * @details Returns the tilt angle that provides optimal forward flight performance,
     *          which may differ from the fully forward position for efficiency or
     *          control authority reasons.
     * 
     * @return Optimal forward flight tilt angle in degrees
     * 
     * @note May be different from get_fully_forward_tilt() for performance optimization
     */
    float get_forward_flight_tilt() const;

    /**
     * @brief Update yaw target angle during tiltrotor transition phases
     * 
     * @details Manages yaw target coordination during transition between VTOL and forward
     *          flight modes. Adjusts yaw target based on tilt_yaw_angle parameter to
     *          maintain proper heading alignment as motors transition between orientations.
     *          
     *          This is critical for maintaining coordinated flight during the transition
     *          phase when motor thrust vectors are changing orientation.
     * 
     * @note Called during transition phases to maintain proper aircraft heading
     * @warning Improper yaw coordination can result in loss of control during transition
     */
    void update_yaw_target();

    /**
     * @brief Check if tiltrotor is currently in vectored thrust mode
     * 
     * @details Returns true when the tiltrotor system is enabled and currently operating
     *          in vectored thrust mode for yaw control. Used to determine if differential
     *          tilt angles are being applied for directional control.
     * 
     * @return true if vectored thrust control is active, false otherwise
     * 
     * @note Only applicable for TILT_TYPE_VECTORED_YAW configurations
     */
    bool is_vectored() const { return enabled() && _is_vectored; }

    /**
     * @brief Check if aircraft has dedicated forward flight motors
     * 
     * @details Indicates whether the aircraft configuration includes fixed forward-facing
     *          motors in addition to the tilting motors. This affects transition logic
     *          and control mixing strategies.
     * 
     * @return true if dedicated forward flight motors are present, false otherwise
     * 
     * @note Determined during setup() based on motor configuration
     */
    bool has_fw_motor() const { return _have_fw_motor; }

    /**
     * @brief Check if aircraft has dedicated VTOL-only motors
     * 
     * @details Indicates whether the aircraft has motors that remain in vertical orientation
     *          and do not tilt. This affects control authority distribution during different
     *          flight phases.
     * 
     * @return true if non-tilting VTOL motors are present, false otherwise
     * 
     * @note Determined during setup() based on tilt_mask configuration
     */
    bool has_vtol_motor() const { return _have_vtol_motor; }

    /**
     * @brief Check if tiltrotor motors are currently active and providing thrust
     * 
     * @details Returns true when the tiltrotor system is enabled and the motors are
     *          currently active (armed and potentially providing thrust). Used for
     *          control logic that depends on motor activity state.
     * 
     * @return true if tiltrotor motors are active, false otherwise
     * 
     * @note Motor activity state is managed by the motor control system
     */
    bool motors_active() const { return enabled() && _motors_active; }

    /**
     * @brief Check if commanded tilt angle has been achieved
     * 
     * @details Returns true when the actual tilt angle matches the commanded angle within
     *          acceptable tolerance. For non-continuous tilt types or when disabled, always
     *          returns true. This is used to determine when transition maneuvers are complete
     *          and when it's safe to change flight modes.
     * 
     * @return true if target tilt angle achieved or not applicable, false if still slewing
     * 
     * @note Critical for transition timing and flight mode change authorization
     * @warning Mode changes during active tilt slewing can result in unexpected behavior
     */
    bool tilt_angle_achieved() const { return !enabled() || (type != TILT_TYPE_CONTINUOUS) || angle_achieved; }

    /**
     * @brief Get current throttle setting for forward flight propulsion
     * 
     * @details Retrieves the throttle level being applied to tilting motors when they
     *          are oriented for forward flight. This is used for thrust management and
     *          performance monitoring during forward flight phases.
     * 
     * @param[out] throttle Reference to store the current forward flight throttle (0.0-1.0)
     * 
     * @return true if valid throttle value available, false if not in forward flight mode
     * 
     * @note Only meaningful when motors are tilted for forward flight operation
     */
    bool get_forward_throttle(float &throttle) const;

    /**
     * @brief Write tiltrotor-specific data to flight log
     * 
     * @details Records current tiltrotor state including tilt angles, throttle settings,
     *          and configuration status to the flight data log. This information is
     *          essential for post-flight analysis and system debugging.
     * 
     * @note Called at logging rate to maintain historical record of tiltrotor operation
     */
    void write_log();

    /**
     * @brief Enable tiltrotor functionality (0=disabled, 1=enabled)
     * 
     * @details Master enable switch for tiltrotor system. When set to 0, all tiltrotor
     *          functionality is disabled and motors operate as fixed VTOL or forward motors.
     *          When set to 1, enables tiltrotor control based on other configuration parameters.
     * 
     * @note Must be set to 1 for any tiltrotor functionality to operate
     */
    AP_Int8 enable;
    
    /**
     * @brief Bitmask specifying which motors can tilt (bit per motor)
     * 
     * @details Bit mask where each bit represents a motor that can tilt. Bit 0 = motor 1,
     *          bit 1 = motor 2, etc. Only motors with corresponding bits set will be
     *          commanded to tilt. Motors not in the mask remain fixed in their default orientation.
     * 
     * @warning Incorrect mask configuration can result in asymmetric thrust and loss of control
     */
    AP_Int16 tilt_mask;
    
    /**
     * @brief Maximum tilt rate when moving toward vertical position (degrees per second)
     * 
     * @details Limits the speed at which motors can tilt from forward to vertical position.
     *          Slower rates provide smoother transitions but increase transition time.
     *          Faster rates reduce transition time but may cause mechanical stress or control issues.
     * 
     * @note Typical values range from 10-60 degrees per second
     * @warning Excessive rates can damage servo mechanisms or cause loss of control
     */
    AP_Int16 max_rate_up_dps;
    
    /**
     * @brief Maximum tilt rate when moving toward forward position (degrees per second)
     * 
     * @details Limits the speed at which motors can tilt from vertical to forward position.
     *          Often set differently from max_rate_up_dps to account for aerodynamic loading
     *          differences during forward transition.
     * 
     * @note May differ from up rate due to aerodynamic and mechanical considerations
     * @warning Excessive rates can damage servo mechanisms or cause loss of control
     */
    AP_Int16 max_rate_down_dps;
    
    /**
     * @brief Maximum tilt angle in degrees (0=vertical, 90=fully forward)
     * 
     * @details Defines the maximum forward tilt angle allowed. This is a critical safety
     *          parameter that prevents over-tilting beyond mechanical limits or aerodynamic
     *          constraints. Should be set based on aircraft design and performance requirements.
     * 
     * @warning Exceeding airframe design limits can cause structural damage or loss of VTOL capability
     */
    AP_Int8  max_angle_deg;
    
    /**
     * @brief Tiltrotor mechanism type selection
     * 
     * @details Selects the type of tiltrotor mechanism:
     *          - 0 (TILT_TYPE_CONTINUOUS): Servo-controlled continuous positioning
     *          - 1 (TILT_TYPE_BINARY): Binary on/off positioning only  
     *          - 2 (TILT_TYPE_VECTORED_YAW): Vectored thrust for yaw control
     *          - 3 (TILT_TYPE_BICOPTER): Bicopter dual-motor configuration
     * 
     * @note Type must match physical hardware configuration for proper operation
     */
    AP_Int8  type;
    
    /**
     * @brief Yaw angle adjustment during tilt operations (degrees)
     * 
     * @details Specifies yaw angle offset to apply during tilt transitions to maintain
     *          proper heading alignment. Used to compensate for aerodynamic effects
     *          or mechanical alignment issues during transition phases.
     * 
     * @note Positive values represent clockwise yaw adjustment
     */
    AP_Float tilt_yaw_angle;
    
    /**
     * @brief Fixed tilt angle for constant-angle operation (degrees)
     * 
     * @details When set to non-zero value, locks tiltrotor at this specific angle instead
     *          of allowing dynamic tilt control. Used for aircraft that operate at a
     *          fixed tilt angle rather than transitioning between VTOL and forward flight.
     * 
     * @note Zero value enables normal dynamic tilt operation
     */
    AP_Float fixed_angle;
    
    /**
     * @brief Gain multiplier for fixed angle tilt control
     * 
     * @details Scaling factor applied to tilt control when operating in fixed angle mode.
     *          Allows fine-tuning of control authority when using fixed_angle parameter.
     * 
     * @note Only applicable when fixed_angle is non-zero
     */
    AP_Float fixed_gain;
    
    /**
     * @brief Tilt angle where flap-like aerodynamic effects become significant (degrees)
     * 
     * @details Defines the tilt angle at which the tilted motors begin to act more like
     *          flaps than propellers, affecting aerodynamic behavior. Used for transition
     *          control logic and airspeed management during tilt operations.
     * 
     * @note Typically set between 30-60 degrees depending on aircraft design
     */
    AP_Float flap_angle_deg;

    /**
     * @brief Current actual tilt angle in degrees (0=vertical, positive=forward)
     * 
     * @details Real-time value of the current tilt angle, updated at main loop rate.
     *          May lag behind commanded angle when slewing due to rate limiting.
     *          Used throughout the system for thrust compensation and control logic.
     * 
     * @note Updated continuously during operation at main loop rate
     */
    float current_tilt;
    
    /**
     * @brief Current throttle level applied to tilting motors (0.0-1.0)
     * 
     * @details Real-time throttle value being sent to the tilting motors. Used for
     *          performance monitoring, logging, and coordination with other control systems.
     * 
     * @note Updated at motor output rate
     */
    float current_throttle;
    
    /**
     * @brief Flag indicating if tiltrotor motors are currently active
     * 
     * @details Set to true when motors are armed and potentially providing thrust.
     *          Used to determine if tilt control should be active and for safety interlocks.
     * 
     * @note Updated by motor control system based on arming state
     */
    bool _motors_active:1;
    
    /**
     * @brief Target yaw angle during transition in centidegrees
     * 
     * @details Desired yaw heading to maintain during tilt transition phases.
     *          Used to coordinate yaw control with tilt operations for smooth transitions.
     * 
     * @note Stored in centidegrees for precision (36000 = 360 degrees)
     */
    float transition_yaw_cd;
    
    /**
     * @brief Timestamp when transition yaw target was last updated (milliseconds)
     * 
     * @details System timestamp of the last transition_yaw_cd update, used for
     *          timeout detection and transition state management.
     * 
     * @note System time in milliseconds since boot
     */
    uint32_t transition_yaw_set_ms;
    
    /**
     * @brief Flag indicating if currently operating in vectored thrust mode
     * 
     * @details Set to true when differential tilt angles are being applied for yaw control.
     *          Used to coordinate vectored thrust operations with other control systems.
     * 
     * @note Only applicable for TILT_TYPE_VECTORED_YAW configurations
     */
    bool _is_vectored;

    /**
     * @brief Enumeration of supported tiltrotor mechanism types
     * 
     * @details Defines the different types of tiltrotor mechanisms supported:
     *          
     *          TILT_TYPE_CONTINUOUS (0): Servo-controlled continuous positioning with smooth
     *          transitions between any angle from vertical to maximum forward tilt.
     *          
     *          TILT_TYPE_BINARY (1): Simple binary mechanism with only two positions -
     *          fully vertical for VTOL and fully forward for cruise flight.
     *          
     *          TILT_TYPE_VECTORED_YAW (2): Advanced vectored thrust system that uses
     *          differential tilt angles between motors to provide yaw control authority.
     *          
     *          TILT_TYPE_BICOPTER (3): Specialized bicopter configuration with two
     *          tilting motors that provide both lift and forward propulsion.
     * 
     * @note Type selection must match physical hardware configuration
     * @warning Incorrect type setting can result in improper motor control and loss of aircraft
     */
    enum {TILT_TYPE_CONTINUOUS    =0,
          TILT_TYPE_BINARY        =1,
          TILT_TYPE_VECTORED_YAW  =2,
          TILT_TYPE_BICOPTER      =3
    };

    /**
     * @brief Parameter group information for ArduPilot parameter system integration
     * 
     * @details Static array defining the parameter structure for the tiltrotor system.
     *          Used by the AP_Param system for parameter storage, retrieval, and
     *          ground control station integration.
     * 
     * @note Automatically handled by the parameter system - do not modify directly
     */
    static const struct AP_Param::GroupInfo var_info[];

private:

    /**
     * @brief Data structure for tiltrotor-specific log messages
     * 
     * @details Packed structure defining the format of tiltrotor log messages written
     *          to the flight data log. Contains timestamp and key tiltrotor state data
     *          for post-flight analysis and system debugging.
     * 
     * @note PACKED attribute ensures consistent memory layout across platforms
     */
    struct PACKED log_tiltrotor {
        LOG_PACKET_HEADER;              ///< Standard log message header
        uint64_t time_us;               ///< Timestamp in microseconds
        float current_tilt;             ///< Current average tilt angle in degrees
        float front_left_tilt;          ///< Front left motor tilt angle in degrees
        float front_right_tilt;         ///< Front right motor tilt angle in degrees
    };

    /**
     * @brief Flag indicating successful completion of tiltrotor system setup
     * 
     * @details Set to true after setup() completes successfully. Used in enabled()
     *          check to ensure system is fully configured before operation.
     */
    bool setup_complete;

    /**
     * @brief Flag indicating presence of dedicated forward flight motors
     * 
     * @details Set during setup() based on motor configuration analysis. True if
     *          the aircraft has fixed forward-facing motors in addition to tilting motors.
     *          Affects transition logic and control authority distribution.
     */
    bool _have_fw_motor;

    /**
     * @brief Flag indicating all motors tilt (no fixed VTOL motors present)
     * 
     * @details Set during setup() when all motors are configured to tilt and no
     *          fixed vertical motors exist. Affects control mixing and transition behavior.
     */
    bool _have_vtol_motor;

    /**
     * @brief Flag indicating current tilt angle matches commanded angle
     * 
     * @details Set to true when actual tilt position is within acceptable tolerance
     *          of the commanded angle. With slow tilt rates, the actual angle can lag
     *          behind the commanded angle during transitions.
     */
    bool angle_achieved;

    /**
     * @brief Reference to parent QuadPlane instance for system integration
     * 
     * @details Provides access to parent quadplane systems including transition
     *          state management, flight modes, and overall VTOL coordination.
     */
    QuadPlane& quadplane;
    
    /**
     * @brief Reference to multicopter motor control system
     * 
     * @details Provides interface to the motor control system for thrust commands,
     *          motor status, and coordination with attitude control systems.
     */
    AP_MotorsMulticopter*& motors;

    /**
     * @brief Pointer to tiltrotor-specific transition controller
     * 
     * @details Manages transition-specific logic for tiltrotor aircraft including
     *          yaw target coordination and multi-rotor control during transitions.
     *          May be null if not required for the current configuration.
     */
    Tiltrotor_Transition* transition;

};

/**
 * @brief Specialized transition controller for tiltrotor aircraft
 * 
 * @details Extends the base SLT_Transition class to provide tiltrotor-specific transition
 *          management between VTOL and forward flight modes. Handles the complex coordination
 *          required when motor thrust vectors are dynamically changing orientation during
 *          transition phases.
 *          
 *          Key responsibilities include:
 *          - Yaw target coordination during tilt operations
 *          - VTOL view management for pilot display systems
 *          - Multi-rotor control authority during forward transitions
 *          - Integration with parent tiltrotor control system
 * 
 * @note Inherits base transition functionality from SLT_Transition
 * @warning Improper transition coordination can result in loss of control during mode changes
 */
class Tiltrotor_Transition : public SLT_Transition
{
friend class Tiltrotor;
public:

    /**
     * @brief Construct tiltrotor-specific transition controller
     * 
     * @details Initializes the transition controller with references to the quadplane,
     *          motor system, and parent tiltrotor controller. Extends base SLT_Transition
     *          functionality with tiltrotor-specific transition management.
     * 
     * @param[in] _quadplane Reference to parent QuadPlane instance
     * @param[in] _motors Reference to multicopter motor control system
     * @param[in] _tiltrotor Reference to parent Tiltrotor control system
     */
    Tiltrotor_Transition(QuadPlane& _quadplane, AP_MotorsMulticopter*& _motors, Tiltrotor& _tiltrotor):SLT_Transition(_quadplane, _motors), tiltrotor(_tiltrotor) {};

    /**
     * @brief Update yaw target during tiltrotor transition phases
     * 
     * @details Overrides base class yaw target management to account for tiltrotor-specific
     *          yaw coordination requirements. Adjusts yaw target based on current tilt angle
     *          and tilt_yaw_angle parameter to maintain proper heading during transitions.
     * 
     * @param[in,out] yaw_target_cd Reference to yaw target in centidegrees to be updated
     * 
     * @return true if yaw target was modified, false if no changes made
     * 
     * @note Called during transition phases to coordinate yaw with tilt operations
     * @warning Improper yaw coordination can cause loss of control during transition
     */
    bool update_yaw_target(float& yaw_target_cd) override;

    /**
     * @brief Determine if VTOL view should be displayed to pilot
     * 
     * @details Overrides base class view selection logic to account for tiltrotor
     *          configuration and current tilt angle. Returns true when pilot should
     *          see VTOL-oriented flight displays rather than forward flight displays.
     * 
     * @return true if VTOL view should be active, false for forward flight view
     * 
     * @note Affects pilot display systems and control feel during transitions
     */
    bool show_vtol_view() const override;

    /**
     * @brief Determine if multirotor control should be used during forward transition
     * 
     * @details Overrides base class control selection to determine when multirotor
     *          control authority should be maintained during forward transitions.
     *          Considers tilt angle and motor configuration to optimize control blending.
     * 
     * @return true if multirotor control should remain active, false to use forward flight control
     * 
     * @note Critical for maintaining control authority during transition phases
     * @warning Incorrect control blending can result in loss of vehicle control
     */
    bool use_multirotor_control_in_fwd_transition() const override;

private:

    /**
     * @brief Reference to parent tiltrotor control system
     * 
     * @details Provides access to tilt angle information, motor configuration,
     *          and tiltrotor-specific state data needed for transition coordination.
     *          Used to synchronize transition logic with tilt operations.
     */
    Tiltrotor& tiltrotor;

};
