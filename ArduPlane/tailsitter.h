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
#include <AP_Motors/AP_MotorsTailsitter.h>
#include <AP_Logger/LogStructure.h>

class QuadPlane;
class AP_MotorsMulticopter;
class Tailsitter_Transition;

/**
 * @brief Tailsitter control system for hybrid VTOL aircraft
 * 
 * @details The Tailsitter class provides comprehensive control functionality for
 *          aircraft that take off and land vertically on their tail but transition
 *          to conventional forward flight. This class integrates with the QuadPlane
 *          system to manage the complex flight dynamics and control requirements
 *          unique to tailsitter configurations.
 * 
 *          Key responsibilities include:
 *          - Managing transition between VTOL and forward flight modes
 *          - Handling control surface mixing for different flight phases
 *          - Coordinating motor control with the AP_MotorsTailsitter system
 *          - Implementing speed scaling and gain scheduling for stability
 *          - Managing vectored thrust configurations when applicable
 * 
 * @note Tailsitter operations require careful parameter tuning and extensive
 *       flight testing due to the complex aerodynamic interactions
 * @warning Improper configuration can result in loss of control during transitions
 * 
 * Source: /ArduPlane/tailsitter.h
 */
class Tailsitter
{
friend class QuadPlane;
friend class Plane;
public:

    /**
     * @brief Constructor for Tailsitter control system
     * 
     * @details Initializes the tailsitter control system with references to the
     *          parent QuadPlane and motors subsystem. Sets up parameter bindings
     *          and prepares the system for configuration and operation.
     * 
     * @param[in] _quadplane Reference to the parent QuadPlane controller
     * @param[in] _motors Reference to the multicopter motors subsystem
     * 
     * @note The constructor does not complete initialization - setup() must be called
     * @warning Both references must remain valid for the lifetime of this object
     */
    Tailsitter(QuadPlane& _quadplane, AP_MotorsMulticopter*& _motors);

    /**
     * @brief Check if tailsitter functionality is enabled and ready
     * 
     * @details Determines if the tailsitter system is both enabled via parameters
     *          and has completed its initialization setup. This is the primary
     *          check used throughout the codebase to determine if tailsitter-specific
     *          control logic should be active.
     * 
     * @return true if tailsitter is enabled and setup is complete, false otherwise
     * 
     * @note Returns false during system initialization even if enable parameter is set
     * @warning Always check this before calling other tailsitter methods
     */
    bool enabled() const { return (enable > 0) && setup_complete;}

    /**
     * @brief Initialize and configure the tailsitter control system
     * 
     * @details Performs complete initialization of the tailsitter system including:
     *          - Validation of motor configuration and control surface setup
     *          - Initialization of the tailsitter motors subsystem
     *          - Setup of transition control logic
     *          - Verification of parameter consistency
     *          - Detection of vectored vs non-vectored configurations
     * 
     * @note Must be called after parameter loading and before flight operations
     * @warning Failure during setup will prevent tailsitter operations
     */
    void setup();

    /**
     * @brief Check if this is a control surface only tailsitter configuration
     * 
     * @details Determines if the tailsitter relies primarily on aerodynamic control
     *          surfaces (elevator, aileron, rudder) rather than differential motor
     *          thrust for attitude control. This affects control mixing strategies
     *          and transition behavior.
     * 
     * @return true if using control surfaces for primary attitude control, false if motor-controlled
     * 
     * @note Control surface tailsitters require airspeed for effective control
     * @warning Control authority is limited at low airspeeds for this configuration
     */
    bool is_control_surface_tailsitter(void) const;

    /**
     * @brief Check if tailsitter is currently in VTOL flight mode
     * 
     * @details Determines if the vehicle is currently operating in a VTOL mode
     *          where tailsitter-specific control logic should be active. This includes
     *          hover modes, VTOL transitions, and other modes where the aircraft
     *          is not in conventional forward flight.
     * 
     * @return true if in VTOL mode requiring tailsitter control, false in forward flight
     * 
     * @note Used to switch between tailsitter and conventional flight control logic
     * @warning Critical for proper control surface and motor mixing
     */
    bool active(void);
    
    /**
     * @brief Generate motor and control surface outputs for tailsitter operation
     * 
     * @details Orchestrates the complete output generation process for tailsitter
     *          aircraft including:
     *          - Motor thrust commands via AP_MotorsTailsitter
     *          - Control surface deflections for attitude control
     *          - Gain scaling based on airspeed and flight phase
     *          - Vectored thrust control when applicable
     * 
     * @note Called from the main control loop at the configured output rate
     * @warning Improper output scaling can cause control oscillations or loss of control
     */
    void output(void);

    /**
     * @brief Process and validate pilot input commands for tailsitter operation
     * 
     * @details Handles different input interpretation modes based on the configured
     *          input type parameter:
     *          - Plane mode: Conventional airplane stick interpretation
     *          - Body-frame roll mode: Roll commands relative to aircraft body
     *          - Combined modes with appropriate coordinate transformations
     * 
     * @note Input processing varies significantly between VTOL and forward flight
     * @warning Incorrect input interpretation can cause unexpected aircraft behavior
     */
    void check_input(void);

    /**
     * @brief Check if transition to forward flight has completed
     * 
     * @details Determines if the aircraft has successfully completed the transition
     *          from VTOL to forward flight mode. This involves checking:
     *          - Aircraft attitude relative to transition angle thresholds
     *          - Airspeed development for effective control surfaces
     *          - Stability of the transition process
     * 
     * @return true if transition to forward flight is complete, false if still transitioning
     * 
     * @note Critical for switching from VTOL to fixed-wing control algorithms
     * @warning Premature transition completion detection can cause control issues
     */
    bool transition_fw_complete(void);

    /**
     * @brief Check if tailsitter is currently in forward flight mode
     * 
     * @details Determines if the tailsitter is operating in conventional forward
     *          flight mode where aerodynamic control surfaces provide primary
     *          attitude control and the aircraft flies like a conventional airplane.
     * 
     * @return true if in forward flight mode, false if in VTOL or transition
     * 
     * @note Complementary to active() - when this returns true, active() returns false
     * @warning Used for control law switching - incorrect detection affects stability
     */
    bool is_in_fw_flight(void) const;

    /**
     * @brief Check if transition to VTOL flight has completed
     * 
     * @details Determines if the aircraft has successfully completed the transition
     *          from forward flight to VTOL mode. This involves verifying:
     *          - Aircraft attitude has reached the configured VTOL angle
     *          - Airspeed has decreased sufficiently for VTOL operations
     *          - Control authority has transferred to motors/props
     * 
     * @return true if transition to VTOL is complete, false if still transitioning
     * 
     * @note Essential for safe landing and hover operations
     * @warning Incomplete VTOL transition can result in hard landings or loss of control
     */
    bool transition_vtol_complete(void) const;

    /**
     * @brief Check if aircraft is currently transitioning to VTOL flight
     * 
     * @details Determines if the tailsitter is actively transitioning from forward
     *          flight to VTOL mode. During this critical phase, special control
     *          logic and safety measures are active.
     * 
     * @param[in] now Current time in milliseconds (0 to use current system time)
     * 
     * @return true if actively transitioning to VTOL, false otherwise
     * 
     * @note Transition phase requires careful monitoring and gradual control handover
     * @warning Aircraft is vulnerable during transition - avoid aggressive maneuvers
     */
    bool in_vtol_transition(uint32_t now = 0) const;

    /**
     * @brief Apply airspeed-based scaling to control surface effectiveness
     * 
     * @details Adjusts control surface gains and authority based on current airspeed
     *          to maintain consistent control feel and stability margins across the
     *          full flight envelope. Critical for tailsitters due to the wide speed
     *          range from hover to cruise flight.
     * 
     * @note Speed scaling is essential for stable operation across flight phases
     * @warning Improper scaling can cause control oscillations at low airspeed
     *          or insufficient authority at high airspeed
     */
    void speed_scaling(void);

    /**
     * @brief Get the configured VTOL transition angle threshold
     * 
     * @details Returns the pitch angle (in degrees) at which the aircraft is
     *          considered to have completed transition to VTOL flight. This angle
     *          defines when the control system switches from forward flight to
     *          VTOL control algorithms.
     * 
     * @return VTOL transition angle in degrees (-90 to +90)
     * 
     * @note Typically set to values between 60-90 degrees for most tailsitters
     * @warning Incorrect angle can cause premature or delayed control mode switching
     */
    int8_t get_transition_angle_vtol() const;

    /**
     * @brief Determine if pitch control should be relaxed during current flight phase
     * 
     * @details Evaluates flight conditions to determine if strict pitch control
     *          should be relaxed to allow for smoother transitions or to prevent
     *          control conflicts during critical flight phases such as landing
     *          or transition completion.
     * 
     * @return true if pitch control should be relaxed, false for normal control
     * 
     * @note Used to improve transition smoothness and landing behavior
     * @warning Relaxed pitch control reduces attitude authority - use carefully
     */
    bool relax_pitch();

    /**
     * @brief Write tailsitter-specific data to flight logs
     * 
     * @details Records tailsitter operational parameters to the flight log for
     *          post-flight analysis including:
     *          - Throttle scaling factors
     *          - Speed scaling parameters
     *          - Minimum throttle values
     *          - Transition state information
     * 
     * @note Called periodically during flight at the configured logging rate
     * @warning Logging rate should not exceed 50Hz to avoid performance impact
     */
    void write_log();

    /**
     * @brief Last applied speed scaling factor for rate limiting
     * 
     * @details Stores the previously applied speed scaling factor to enable
     *          smooth rate limiting when the TAILSITTER_GSCL_ATT_THR option
     *          is enabled. Prevents abrupt changes in control authority that
     *          could cause oscillations or control instability.
     * 
     * @note Value of 1.0 represents no scaling applied
     * @warning Rapid changes in scaling can cause control oscillations
     */
    float last_spd_scaler = 1.0f; // used to slew rate limiting with TAILSITTER_GSCL_ATT_THR option

    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Tailsitter input interpretation modes
     * 
     * @details Defines how pilot stick inputs are interpreted and applied to
     *          the tailsitter control system. These modes can be combined to
     *          provide different control behaviors for different flight phases.
     */
    enum input {
        TAILSITTER_INPUT_PLANE   = (1U<<0), ///< Enable plane-style stick interpretation (elevator/aileron)
        TAILSITTER_INPUT_BF_ROLL = (1U<<1)  ///< Enable body-frame roll commands relative to aircraft orientation
    };

    /**
     * @brief Gain scaling mask options for tailsitter control
     * 
     * @details Bitfield defining which gain scaling methods are enabled for
     *          tailsitter control. Multiple methods can be combined to achieve
     *          optimal control characteristics across the flight envelope.
     */
    enum gscl_mask {
        TAILSITTER_GSCL_THROTTLE   = (1U<<0), ///< Enable throttle-based gain scaling
        TAILSITTER_GSCL_ATT_THR    = (1U<<1), ///< Enable attitude/throttle combined scaling with rate limiting
        TAILSITTER_GSCL_DISK_THEORY = (1U<<2), ///< Enable disk loading theory-based scaling
        TAILSITTER_GSCL_ALTITUDE   = (1U<<3), ///< Enable altitude-based gain scaling
    };

    // Tailsitter configuration parameters
    AP_Int8 enable;                      ///< Enable tailsitter functionality (0=disabled, 1=enabled)
    AP_Int8 transition_angle_fw;         ///< Pitch angle for transition to forward flight (degrees)
    AP_Float transition_rate_fw;         ///< Rate limit for forward flight transition (deg/s)
    AP_Int8 transition_angle_vtol;       ///< Pitch angle for transition to VTOL flight (degrees)
    AP_Float transition_rate_vtol;       ///< Rate limit for VTOL transition (deg/s)
    AP_Float transition_throttle_vtol;   ///< Throttle level during VTOL transition (0-1)
    AP_Int8 input_type;                  ///< Input interpretation mode (bitmask of input enum)
    AP_Float vectored_forward_gain;      ///< Vectored thrust gain for forward flight
    AP_Float vectored_hover_gain;        ///< Vectored thrust gain for hover flight
    AP_Float vectored_hover_power;       ///< Vectored thrust power factor for hover
    AP_Float throttle_scale_max;         ///< Maximum throttle scaling factor
    AP_Float gain_scaling_min;           ///< Minimum gain scaling factor
    AP_Float max_roll_angle;             ///< Maximum roll angle in VTOL modes (degrees)
    AP_Int16 motor_mask;                 ///< Bitmask of motors used for tailsitter control
    AP_Float scaling_speed_min;          ///< Minimum airspeed for gain scaling (m/s)
    AP_Float scaling_speed_max;          ///< Maximum airspeed for gain scaling (m/s)
    AP_Int16 gain_scaling_mask;          ///< Gain scaling methods enabled (bitmask of gscl_mask)
    AP_Float disk_loading;               ///< Propeller disk loading factor (N/m²)
    AP_Float VTOL_roll_scale;            ///< Roll axis scaling factor in VTOL modes
    AP_Float VTOL_pitch_scale;           ///< Pitch axis scaling factor in VTOL modes
    AP_Float VTOL_yaw_scale;             ///< Yaw axis scaling factor in VTOL modes
    AP_Float disk_loading_min_outflow;   ///< Minimum outflow velocity for disk loading calculations (m/s)

    /**
     * @brief Tailsitter-specific motor controller instance
     * 
     * @details Pointer to the specialized motor controller that handles the unique
     *          requirements of tailsitter aircraft including vectored thrust control,
     *          transition-specific motor mixing, and integration with control surfaces.
     * 
     * @note Initialized during setup() if tailsitter configuration is detected
     * @warning Null pointer if tailsitter is not enabled or setup failed
     */
    AP_MotorsTailsitter* tailsitter_motors;

private:

    // Tailsitter specific log message
    struct PACKED log_tailsitter {
        LOG_PACKET_HEADER;
        uint64_t time_us;
        float throttle_scaler;
        float speed_scaler;
        float min_throttle;
    };

    // Data to be logged
    struct {
        float throttle_scaler;
        float speed_scaler;
        float min_throttle;
    } log_data;


    bool setup_complete;

    // true when flying a tilt-vectored tailsitter
    bool _is_vectored;

    // true is outputs are configured
    bool _have_elevator;
    bool _have_aileron;
    bool _have_rudder;
    bool _have_elevon;
    bool _have_v_tail;

    // references for convenience
    QuadPlane& quadplane;
    AP_MotorsMulticopter*& motors;

    // transition logic
    Tailsitter_Transition* transition;

};


/**
 * @brief Tailsitter-specific transition control system
 * 
 * @details Manages the complex transition process for tailsitter aircraft between
 *          VTOL and forward flight modes. Inherits from the base Transition class
 *          and implements tailsitter-specific transition logic including:
 *          - Angle-based transition detection and control
 *          - Rate-limited attitude changes during transitions
 *          - Integration with tailsitter control surface and motor systems
 *          - State machine management for transition phases
 * 
 * @note Transitions are critical flight phases requiring careful parameter tuning
 * @warning Improper transition control can result in loss of control or crash
 * 
 * Source: /ArduPlane/tailsitter.h
 */
class Tailsitter_Transition : public Transition
{
friend class Tailsitter;
public:

    /**
     * @brief Constructor for tailsitter transition controller
     * 
     * @details Initializes the tailsitter transition system with references to
     *          the parent systems. Inherits base transition functionality and
     *          adds tailsitter-specific transition control logic.
     * 
     * @param[in] _quadplane Reference to the parent QuadPlane controller
     * @param[in] _motors Reference to the multicopter motors subsystem
     * @param[in] _tailsitter Reference to the parent Tailsitter controller
     * 
     * @note All references must remain valid for the lifetime of this object
     */
    Tailsitter_Transition(QuadPlane& _quadplane, AP_MotorsMulticopter*& _motors, Tailsitter& _tailsitter):Transition(_quadplane, _motors), tailsitter(_tailsitter) {};

    /**
     * @brief Update transition state and control logic
     * 
     * @details Main update function called during forward flight transitions.
     *          Manages the transition state machine, applies rate limiting,
     *          and coordinates with the tailsitter control system.
     * 
     * @note Called at the main loop rate during transition phases
     * @warning Critical for safe transition execution
     */
    void update() override;

    /**
     * @brief Update VTOL-specific transition logic
     * 
     * @details Handles transition updates when transitioning to VTOL flight mode.
     *          Manages attitude rate limiting, throttle control, and ensures
     *          smooth handover to VTOL control systems.
     * 
     * @note Called during VTOL transition phases
     * @warning Improper VTOL transition can cause hard landings
     */
    void VTOL_update() override;

    /**
     * @brief Force transition to complete immediately
     * 
     * @details Emergency function to immediately mark the transition as complete,
     *          bypassing normal transition logic. Used in emergency situations
     *          or when manual override is required.
     * 
     * @warning Should only be used in emergency situations as it may cause
     *          abrupt control changes that could affect flight stability
     */
    void force_transition_complete() override;

    /**
     * @brief Check if transition has completed
     * 
     * @details Returns true when the transition state machine has reached
     *          the TRANSITION_DONE state, indicating that the aircraft has
     *          successfully completed its transition.
     * 
     * @return true if transition is complete, false if still in progress
     */
    bool complete() const override { return transition_state == TRANSITION_DONE; }

    /**
     * @brief Initialize transition back to forward flight
     * 
     * @details Resets the transition state machine and prepares for a new
     *          transition from VTOL to forward flight mode. Initializes
     *          timing variables and sets up initial conditions.
     * 
     * @note Called when starting a new forward transition sequence
     */
    void restart() override;

    /**
     * @brief Get current transition state for logging
     * 
     * @details Returns the current transition state as a numeric value
     *          suitable for inclusion in flight logs for post-flight analysis.
     * 
     * @return Current transition state as uint8_t
     */
    uint8_t get_log_transition_state() const override { return static_cast<uint8_t>(transition_state); }

    bool active_frwd() const override { return transition_state == TRANSITION_ANGLE_WAIT_FW; }

    bool show_vtol_view() const override;

    void set_FW_roll_pitch(int32_t& nav_pitch_cd, int32_t& nav_roll_cd) override;

    bool allow_stick_mixing() const override;

    MAV_VTOL_STATE get_mav_vtol_state() const override;

    bool set_VTOL_roll_pitch_limit(int32_t& nav_roll_cd, int32_t& nav_pitch_cd) override;

    bool allow_weathervane() override;

private:

    /**
     * @brief Tailsitter transition state machine states
     * 
     * @details Defines the possible states during tailsitter transitions:
     *          - TRANSITION_ANGLE_WAIT_FW: Waiting for aircraft to reach forward flight angle
     *          - TRANSITION_ANGLE_WAIT_VTOL: Waiting for aircraft to reach VTOL flight angle  
     *          - TRANSITION_DONE: Transition completed successfully
     */
    enum {
        TRANSITION_ANGLE_WAIT_FW,   ///< Transitioning to forward flight, waiting for angle
        TRANSITION_ANGLE_WAIT_VTOL, ///< Transitioning to VTOL, waiting for angle
        TRANSITION_DONE             ///< Transition process completed
    } transition_state;

    // Transition timing and state tracking
    uint32_t vtol_transition_start_ms;    ///< Timestamp when VTOL transition began (milliseconds)
    float vtol_transition_initial_pitch;  ///< Initial pitch angle when VTOL transition started (degrees)

    uint32_t vtol_limit_start_ms;         ///< Timestamp when VTOL rate limiting began (milliseconds) 
    float vtol_limit_initial_pitch;       ///< Initial pitch angle for VTOL rate limiting (degrees)

    uint32_t fw_limit_start_ms;           ///< Timestamp when forward flight rate limiting began (milliseconds)
    float fw_limit_initial_pitch;         ///< Initial pitch angle for forward flight rate limiting (degrees)

    uint32_t fw_transition_start_ms;      ///< Timestamp when forward flight transition began (milliseconds)
    float fw_transition_initial_pitch;    ///< Initial pitch angle when forward flight transition started (degrees)

    uint32_t last_vtol_mode_ms;           ///< Timestamp of last VTOL control mode activation (milliseconds)

    Tailsitter& tailsitter;                   ///< Reference to parent tailsitter controller

};
