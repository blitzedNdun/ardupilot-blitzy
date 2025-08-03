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

/**
 * @file transition.h
 * @brief VTOL transition control system for quadplane and hybrid aircraft
 * 
 * @details This file implements the transition control interfaces for VTOL 
 *          (Vertical Take-Off and Landing) aircraft, enabling smooth transitions 
 *          between multirotor hover flight and fixed-wing forward flight modes.
 *          The system provides safety-critical state management and control 
 *          authority distribution during transition phases.
 * 
 * @section transition_overview Transition System Overview
 * 
 * The transition system manages the complex process of converting between 
 * hover and forward flight modes on quadplane aircraft. This involves:
 * - Coordinated throttle and motor control handoff
 * - Airspeed-dependent transition timing
 * - Attitude control authority blending
 * - Safety validation and monitoring
 * - Integration with tiltrotor mechanisms
 * 
 * @section transition_safety Safety Considerations
 * 
 * Transition phases are inherently high-risk due to:
 * - Aerodynamic instability at low airspeeds
 * - Control authority handoff between different actuators
 * - Potential for motor failure during critical phases
 * - Ground proximity during takeoff/landing transitions
 * 
 * @section transition_parameters Key Parameters
 * 
 * Critical parameters affecting transition behavior:
 * - Q_TRANSITION_MS: Maximum transition time (default: 5000ms)
 * - Q_TRANS_FAIL: Transition timeout action (0=warn, 1=failsafe)
 * - ARSPD_FBW_MIN: Minimum airspeed for forward flight
 * - Q_M_SPIN_ARM: Motor spin when armed for transition readiness
 * - Q_TILT_MASK: Motor tilt configuration for tiltrotor aircraft
 * 
 * @author ArduPilot Development Team
 * @see QuadPlane
 * @see AP_MotorsMulticopter
 * @see MAV_VTOL_STATE
 */

#pragma once
#include <GCS_MAVLink/GCS_MAVLink.h>

class QuadPlane;
class AP_MotorsMulticopter;

/**
 * @class Transition
 * @brief Abstract base class for VTOL transition control implementations
 * 
 * @details This class defines the interface for managing transitions between
 *          multirotor and fixed-wing flight modes on quadplane aircraft.
 *          Different transition strategies can be implemented by deriving
 *          from this base class and implementing the pure virtual methods.
 * 
 * @section transition_states Transition States
 * 
 * The transition system operates through several distinct states:
 * - VTOL Mode: Pure multirotor flight with hover capability
 * - Forward Transition: Converting from hover to forward flight
 * - Fixed-Wing Mode: Pure fixed-wing flight with conventional control
 * - Back Transition: Converting from forward flight to hover
 * 
 * @section safety_validation Safety Validation Requirements
 * 
 * All transition implementations must ensure:
 * - Smooth control authority handoff between motor types
 * - Continuous attitude stabilization during transitions
 * - Airspeed monitoring and stall prevention
 * - Emergency abort capability at any transition phase
 * - Ground proximity awareness during low-speed phases
 * 
 * @warning Transition phases are safety-critical operations. Improper
 *          implementation can result in loss of control or aircraft damage.
 */
class Transition
{
public:

    /**
     * @brief Constructor for transition control interface
     * 
     * @param[in] _quadplane Reference to parent quadplane object
     * @param[in] _motors Pointer reference to multirotor motor controller
     * 
     * @details Initializes the transition controller with references to the
     *          parent quadplane system and motor controllers. These references
     *          provide access to vehicle state, configuration parameters,
     *          and control outputs necessary for transition management.
     */
    Transition(QuadPlane& _quadplane, AP_MotorsMulticopter*& _motors):quadplane(_quadplane),motors(_motors) {};

    /**
     * @brief Main transition state update method
     * 
     * @details Updates the transition state machine and manages control
     *          authority distribution between multirotor and fixed-wing
     *          control systems. Called at the main loop rate (typically 400Hz)
     *          during active transition phases.
     * 
     * @note This method must be implemented by all transition types
     * @warning Must maintain real-time execution constraints (<2.5ms)
     */
    virtual void update() = 0;

    /**
     * @brief VTOL-specific update for transition control
     * 
     * @details Handles VTOL-specific aspects of transition control including
     *          multirotor motor management, hover control authority, and
     *          transition timing. Called during VTOL flight modes and
     *          transition phases.
     * 
     * @note Implementation must ensure smooth motor control transitions
     * @see update()
     */
    virtual void VTOL_update() = 0;

    /**
     * @brief Forces immediate completion of current transition
     * 
     * @details Emergency method to bypass normal transition timing and
     *          immediately complete the current transition phase. Used
     *          for emergency situations or when transition timeout occurs.
     * 
     * @warning Should only be used when normal transition completion
     *          is not achievable or poses safety risks
     * 
     * @note Sets transition state to completed regardless of airspeed
     *       or other completion criteria
     */
    virtual void force_transition_complete() = 0;

    /**
     * @brief Check if current transition is complete
     * 
     * @return true if transition has completed successfully
     * @return false if transition is still in progress
     * 
     * @details Evaluates transition completion criteria including:
     *          - Minimum airspeed achievement for forward transitions
     *          - Stable hover conditions for back transitions
     *          - Timeout conditions and emergency completion
     *          - Control authority handoff completion
     */
    virtual bool complete() const = 0;

    /**
     * @brief Restart the current transition from initial state
     * 
     * @details Resets transition state machine to initial conditions,
     *          clearing any stored timing, airspeed targets, or control
     *          blending factors. Used when re-entering transition mode
     *          or recovering from failed transitions.
     * 
     * @note Does not change flight mode, only resets transition state
     */
    virtual void restart() = 0;

    /**
     * @brief Get current transition state for logging
     * 
     * @return uint8_t Numeric representation of current transition state
     * 
     * @details Returns implementation-specific transition state value
     *          for inclusion in flight logs. Enables post-flight analysis
     *          of transition behavior and performance.
     * 
     * @see SLT_Transition::transition_state for example state values
     */
    virtual uint8_t get_log_transition_state() const = 0;

    /**
     * @brief Check if forward transition is actively controlling aircraft
     * 
     * @return true if forward transition is active and controlling attitude
     * @return false if not in forward transition control mode
     * 
     * @details Indicates whether the forward transition controller is
     *          actively managing aircraft attitude and thrust. Used by
     *          flight mode logic to determine control authority distribution.
     */
    virtual bool active_frwd() const = 0;

    /**
     * @brief Determine if VTOL view should be shown in ground station
     * 
     * @return true if GCS should display VTOL-oriented view
     * @return false if GCS should display fixed-wing oriented view
     * 
     * @details Controls ground control station display orientation during
     *          transition phases. VTOL view typically shows multirotor-style
     *          attitude indicators and control surfaces.
     */
    virtual bool show_vtol_view() const = 0;

    /**
     * @brief Set fixed-wing roll and pitch control outputs during transition
     * 
     * @param[in,out] nav_pitch_cd Navigation pitch command in centidegrees
     * @param[in,out] nav_roll_cd Navigation roll command in centidegrees
     * 
     * @details Allows transition controller to modify fixed-wing control
     *          surface commands during transition phases. Typically used
     *          to blend between multirotor and fixed-wing control authority
     *          or apply transition-specific control adjustments.
     * 
     * @note Default implementation provides no modification
     */
    virtual void set_FW_roll_pitch(int32_t& nav_pitch_cd, int32_t& nav_roll_cd) {};

    /**
     * @brief Set fixed-wing roll angle limits during transition
     * 
     * @param[in,out] roll_limit_cd Maximum roll angle in centidegrees
     * @return true if roll limit was modified by transition controller
     * @return false if no modification applied (default behavior)
     * 
     * @details Allows transition controller to impose roll angle limits
     *          during critical transition phases. Used to prevent excessive
     *          bank angles that could interfere with transition completion.
     * 
     * @note Default implementation returns false (no limit modification)
     */
    virtual bool set_FW_roll_limit(int32_t& roll_limit_cd) { return false; }

    /**
     * @brief Check if throttle mixing updates are allowed
     * 
     * @return true if throttle mixing can be updated (default)
     * @return false if throttle mixing should be frozen
     * 
     * @details Controls whether the throttle mixing system can update
     *          motor output distribution during transition. Some transition
     *          phases may require fixed mixing ratios for stability.
     * 
     * @see AP_MotorsMulticopter::update_throttle_mix()
     */
    virtual bool allow_update_throttle_mix() const { return true; }

    /**
     * @brief Update yaw target during transition phases
     * 
     * @param[in,out] yaw_target_cd Desired yaw angle in centidegrees
     * @return true if yaw target was modified by transition controller
     * @return false if no yaw target modification (default)
     * 
     * @details Allows transition controller to modify yaw targets during
     *          transition phases. May be used to maintain heading during
     *          forward transitions or align with runway heading.
     * 
     * @note Default implementation provides no yaw target modification
     */
    virtual bool update_yaw_target(float& yaw_target_cd) { return false; }

    /**
     * @brief Get MAVLink VTOL state for telemetry reporting
     * 
     * @return MAV_VTOL_STATE Current VTOL state per MAVLink standard
     * 
     * @details Returns standardized VTOL state for ground control station
     *          display and logging. States include:
     *          - MAV_VTOL_STATE_UNDEFINED: State unknown or invalid
     *          - MAV_VTOL_STATE_TRANSITION_TO_FW: Transitioning to fixed-wing
     *          - MAV_VTOL_STATE_TRANSITION_TO_MC: Transitioning to multirotor
     *          - MAV_VTOL_STATE_MC: Multirotor flight mode
     *          - MAV_VTOL_STATE_FW: Fixed-wing flight mode
     * 
     * @see MAVLink common message set specification
     */
    virtual MAV_VTOL_STATE get_mav_vtol_state() const = 0;

    /**
     * @brief Set VTOL roll and pitch limits during transition
     * 
     * @param[in,out] nav_roll_cd Roll command in centidegrees (limited)
     * @param[in,out] nav_pitch_cd Pitch command in centidegrees (limited)
     * @return true if limits were applied by transition controller
     * @return false if no limits applied (default behavior)
     * 
     * @details Allows transition controller to impose attitude limits on
     *          VTOL control commands during transition phases. Used to
     *          prevent excessive attitudes that could interfere with
     *          successful transition completion.
     * 
     * @note Default implementation applies no limits
     */
    virtual bool set_VTOL_roll_pitch_limit(int32_t& nav_roll_cd, int32_t& nav_pitch_cd) { return false; }

    /**
     * @brief Check if weathervaning is allowed during transition
     * 
     * @return true if weathervaning behavior is permitted (default)
     * @return false if weathervaning should be disabled
     * 
     * @details Controls whether the aircraft can automatically align with
     *          wind direction during hover phases of transition. Some
     *          transition phases may require fixed heading maintenance.
     * 
     * @see QuadPlane::weathervane
     */
    virtual bool allow_weathervane() { return true; }

    /**
     * @brief Store current fixed-wing pitch angle for transition reference
     * 
     * @details Records the current fixed-wing navigation pitch angle for
     *          use in transition calculations. Typically called when
     *          switching from fixed-wing to VTOL control modes to maintain
     *          smooth attitude transitions.
     * 
     * @note Default implementation provides no storage
     */
    virtual void set_last_fw_pitch(void) {}

    /**
     * @brief Check if manual stick mixing is allowed during transition
     * 
     * @return true if pilot stick inputs should be mixed (default)
     * @return false if stick mixing should be disabled
     * 
     * @details Controls whether pilot manual control inputs are blended
     *          with autonomous transition control. Some critical transition
     *          phases may disable manual input to ensure completion.
     * 
     * @warning Disabling stick mixing removes pilot override capability
     */
    virtual bool allow_stick_mixing() const { return true; }

    /**
     * @brief Check if multirotor control should be used in forward transition
     * 
     * @return true if multirotor control authority should be maintained
     * @return false if fixed-wing control should dominate (default)
     * 
     * @details Determines control authority distribution during forward
     *          transition phases. Some aircraft configurations benefit from
     *          continued multirotor control even during forward flight
     *          portions of transition.
     * 
     * @note Critical for aircraft with separate lift and thrust motors
     */
    virtual bool use_multirotor_control_in_fwd_transition() const { return false; }

protected:

    /**
     * @brief Reference to parent quadplane object
     * 
     * @details Provides access to vehicle state, parameters, sensors,
     *          and other quadplane subsystems required for transition
     *          control. Used throughout transition implementations.
     */
    QuadPlane& quadplane;
    
    /**
     * @brief Pointer reference to multirotor motor controller
     * 
     * @details Provides direct access to multirotor motor control
     *          outputs for transition management. Motor controller
     *          handles individual motor mixing and output generation.
     */
    AP_MotorsMulticopter*& motors;

};

/**
 * @class SLT_Transition
 * @brief Separate Lift Thrust transition controller for quadplane aircraft
 * 
 * @details Implements transition control for quadplane aircraft with separate
 *          lift and thrust motor systems. This configuration uses dedicated
 *          multirotor motors for vertical lift and separate propellers or
 *          push/pull motors for forward thrust. The transition process
 *          coordinates between these two motor systems while managing
 *          airspeed buildup and control authority handoff.
 * 
 * @section slt_operation Operational Characteristics
 * 
 * Separate Lift Thrust (SLT) aircraft offer several advantages:
 * - Independent control of lift and thrust forces
 * - Improved efficiency in forward flight (lift motors can be stopped)
 * - Better redundancy with separated motor systems  
 * - Simplified mechanical design (no tilting mechanisms required)
 * 
 * @section slt_transition_phases Transition Phases
 * 
 * Forward Transition Sequence:
 * 1. TRANSITION_AIRSPEED_WAIT: Build airspeed using thrust motors while
 *    maintaining altitude with lift motors
 * 2. TRANSITION_TIMER: Timed handoff period with control authority blending
 * 3. TRANSITION_DONE: Pure fixed-wing flight with lift motors stopped
 * 
 * Back Transition Sequence (reverse order):
 * 1. Restart lift motors and begin altitude control
 * 2. Reduce forward thrust and blend control authority
 * 3. Achieve stable hover with pure multirotor control
 * 
 * @section slt_safety Safety Considerations
 * 
 * Critical safety aspects for SLT transitions:
 * - Minimum airspeed must be achieved before disabling lift motors
 * - Control authority handoff must be smooth to prevent attitude upsets
 * - Emergency lift motor restart capability during failed transitions
 * - Ground proximity monitoring during low-speed phases
 * - Battery capacity monitoring for dual motor system power requirements
 * 
 * @section slt_parameters Configuration Parameters
 * 
 * Key parameters for SLT transition tuning:
 * - Q_TRANSITION_MS: Maximum transition time (5000ms default)
 * - ARSPD_FBW_MIN: Minimum airspeed for transition completion
 * - Q_TRANS_FAIL: Action on transition timeout (0=warn, 1=failsafe)
 * - Q_M_SPIN_ARM: Motor spin when armed for immediate transition readiness
 * - Q_ASSIST_SPEED: Speed below which lift motors provide assistance
 * - Q_TRANS_DECEL: Deceleration rate for back transitions
 * 
 * @warning SLT aircraft require careful weight and balance considerations
 *          due to the separated motor configuration and different flight
 *          characteristics between hover and forward flight modes.
 */
class SLT_Transition : public Transition
{
public:

    /**
     * @brief Inherit constructor from base Transition class
     * 
     * @details Uses the parent Transition constructor to initialize
     *          quadplane and motors references. No additional initialization
     *          required for SLT-specific transition controller.
     */
    using Transition::Transition;

    /**
     * @brief Main transition state machine update
     * 
     * @details Manages the SLT transition state machine progression through
     *          airspeed wait, timer-based handoff, and completion phases.
     *          Coordinates thrust motor acceleration, lift motor management,
     *          and control authority distribution based on current airspeed
     *          and transition timing.
     * 
     * @note Called at main loop rate (400Hz) during active transitions
     * @see transition_state for state definitions
     * @warning Monitors for transition timeout and emergency conditions
     */
    void update() override;

    /**
     * @brief VTOL-specific update for SLT transition management
     * 
     * @details Handles multirotor motor control during transition phases,
     *          managing lift motor thrust output, stabilization authority,
     *          and coordination with forward thrust motors. Ensures smooth
     *          altitude control during airspeed buildup phases.
     * 
     * @note Maintains hover capability until minimum forward airspeed achieved
     * @see update() for main transition state management
     */
    void VTOL_update() override;

    /**
     * @brief Force immediate completion of SLT transition
     * 
     * @details Emergency method to bypass normal airspeed and timing
     *          requirements for transition completion. Sets transition
     *          state directly to TRANSITION_DONE and enables pure
     *          fixed-wing control mode regardless of current conditions.
     * 
     * @warning Use only when normal transition completion is impossible
     *          or poses greater safety risk than forced completion
     * 
     * @note May result in sudden control authority changes if airspeed
     *       is insufficient for stable fixed-wing flight
     */
    void force_transition_complete() override;

    /**
     * @brief Check if SLT transition has completed successfully
     * 
     * @return true if transition_state == TRANSITION_DONE
     * @return false if transition still in progress
     * 
     * @details Simple state check for transition completion. SLT transitions
     *          are complete when the state machine reaches TRANSITION_DONE,
     *          indicating successful airspeed achievement and control handoff.
     */
    bool complete() const override { return transition_state == TRANSITION_DONE; }

    /**
     * @brief Restart SLT transition from initial state
     * 
     * @details Resets transition state machine to TRANSITION_AIRSPEED_WAIT,
     *          clearing all timing variables and cached states. Used when
     *          re-entering transition mode or recovering from failed attempts.
     * 
     * @note Does not affect current motor outputs, only resets state tracking
     */
    void restart() override { transition_state = TRANSITION_AIRSPEED_WAIT; }

    /**
     * @brief Get numeric transition state for logging
     * 
     * @return uint8_t Current transition_state cast to unsigned 8-bit value
     * 
     * @details Returns the current transition state as a numeric value
     *          for inclusion in flight data logs. Enables post-flight
     *          analysis of transition timing and progression.
     * 
     * @see transition_state enumeration for state value meanings
     */
    uint8_t get_log_transition_state() const override { return static_cast<uint8_t>(transition_state); }

    /**
     * @brief Check if forward transition is actively controlling the aircraft
     * 
     * @return true if forward transition phase is active and controlling attitude
     * @return false if not in forward transition control phase
     * 
     * @details Indicates whether the SLT forward transition controller is
     *          actively managing aircraft attitude and motor outputs. Used
     *          by flight mode logic to determine control authority distribution
     *          between multirotor and fixed-wing control systems.
     */
    bool active_frwd() const override;

    /**
     * @brief Determine ground station display orientation for SLT aircraft
     * 
     * @return true if GCS should show VTOL-oriented display
     * @return false if GCS should show fixed-wing oriented display
     * 
     * @details Controls ground control station attitude display during
     *          SLT transition phases. VTOL view shows multirotor-style
     *          indicators during hover and early transition phases.
     */
    bool show_vtol_view() const override;

    /**
     * @brief Modify fixed-wing control outputs during SLT transition
     * 
     * @param[in,out] nav_pitch_cd Navigation pitch command in centidegrees
     * @param[in,out] nav_roll_cd Navigation roll command in centidegrees
     * 
     * @details Applies SLT-specific modifications to fixed-wing control
     *          surface commands during transition phases. May blend between
     *          multirotor attitude control and fixed-wing control authority
     *          based on transition progress and airspeed.
     * 
     * @note Smooths control authority handoff between motor systems
     */
    void set_FW_roll_pitch(int32_t& nav_pitch_cd, int32_t& nav_roll_cd) override;

    /**
     * @brief Apply SLT-specific roll angle limits during transition
     * 
     * @param[in,out] roll_limit_cd Maximum roll angle in centidegrees
     * @return true if roll limit was modified by SLT transition controller
     * @return false if no roll limit modification applied
     * 
     * @details Imposes roll angle limits during critical SLT transition
     *          phases to prevent excessive bank angles that could interfere
     *          with airspeed buildup or control authority handoff. Limits
     *          are typically most restrictive during TRANSITION_AIRSPEED_WAIT.
     */
    bool set_FW_roll_limit(int32_t& roll_limit_cd) override;

    /**
     * @brief Control throttle mixing updates during SLT transition
     * 
     * @return true if throttle mixing updates are allowed
     * @return false if throttle mixing should be frozen
     * 
     * @details Controls whether the multirotor throttle mixing system
     *          can update motor output distribution during SLT transition
     *          phases. Some phases may require fixed mixing ratios for
     *          smooth transition progression.
     * 
     * @note Critical for maintaining stable lift during airspeed buildup
     */
    bool allow_update_throttle_mix() const override;

    /**
     * @brief Get MAVLink VTOL state for SLT transition telemetry
     * 
     * @return MAV_VTOL_STATE Current VTOL state per MAVLink standard
     * 
     * @details Returns appropriate MAVLink VTOL state based on current
     *          SLT transition phase:
     *          - MAV_VTOL_STATE_TRANSITION_TO_FW: During forward transition
     *          - MAV_VTOL_STATE_TRANSITION_TO_MC: During back transition  
     *          - MAV_VTOL_STATE_MC: In hover/multirotor mode
     *          - MAV_VTOL_STATE_FW: In fixed-wing mode
     * 
     * @see MAVLink specification for complete state definitions
     */
    MAV_VTOL_STATE get_mav_vtol_state() const override;

    /**
     * @brief Apply SLT-specific VTOL attitude limits during transition
     * 
     * @param[in,out] nav_roll_cd Roll command in centidegrees (limited)
     * @param[in,out] nav_pitch_cd Pitch command in centidegrees (limited)  
     * @return true if attitude limits were applied
     * @return false if no limits applied
     * 
     * @details Imposes attitude limits on multirotor control commands
     *          during SLT transition phases. Prevents excessive attitudes
     *          that could interfere with forward airspeed buildup or
     *          stable transition completion.
     * 
     * @note Limits are most restrictive during airspeed wait phase
     */
    bool set_VTOL_roll_pitch_limit(int32_t& nav_roll_cd, int32_t& nav_pitch_cd) override;

    /**
     * @brief Store fixed-wing pitch angle for SLT transition reference
     * 
     * @details Records current fixed-wing navigation pitch angle and
     *          timestamp for use in SLT transition calculations. Used
     *          to maintain smooth pitch transitions when switching
     *          between control modes and to track pitch authority handoff.
     * 
     * @note Stored values used for blending during transition phases
     * @see last_fw_nav_pitch_cd, last_fw_mode_ms
     */
    void set_last_fw_pitch(void) override;

protected:

    /**
     * @enum Transition State Definitions
     * @brief SLT transition state machine states
     * 
     * @details Defines the three primary states of SLT transition progression:
     * 
     * **TRANSITION_AIRSPEED_WAIT**: Initial transition state where the aircraft
     * builds forward airspeed using thrust motors while maintaining altitude
     * with lift motors. Continues until minimum forward flight airspeed is
     * achieved (typically ARSPD_FBW_MIN parameter value).
     * 
     * **TRANSITION_TIMER**: Timed handoff period with progressive control
     * authority blending from multirotor to fixed-wing systems. Duration
     * controlled by Q_TRANSITION_MS parameter. Lift motor thrust gradually
     * reduced as fixed-wing control authority increases.
     * 
     * **TRANSITION_DONE**: Transition completed successfully. Aircraft is
     * in pure fixed-wing flight mode with lift motors stopped and full
     * control authority transferred to aerodynamic surfaces and thrust motors.
     * 
     * @warning State transitions must occur in sequence to ensure flight safety.
     *          Skipping states (except via force_transition_complete()) can
     *          result in control authority gaps or sudden attitude changes.
     */
    enum {
        TRANSITION_AIRSPEED_WAIT,    ///< Building airspeed with lift motors active
        TRANSITION_TIMER,            ///< Timed control authority handoff phase  
        TRANSITION_DONE              ///< Transition complete, pure fixed-wing flight
    } transition_state;

    /**
     * @brief Transition start timestamp in milliseconds
     * 
     * @details Records the system timestamp when transition was initiated,
     *          used for timeout monitoring and timed phase progression.
     *          Compared against Q_TRANSITION_MS parameter to detect
     *          transition timeouts requiring emergency completion.
     * 
     * @note Timestamp based on AP_HAL::millis() system time
     * @see transition_low_airspeed_ms for airspeed-specific timing
     */
    uint32_t transition_start_ms;
    
    /**
     * @brief Low airspeed condition start timestamp
     * 
     * @details Records when airspeed dropped below minimum threshold
     *          during transition, used for airspeed-based state decisions
     *          and timeout monitoring. Helps detect stalled transitions
     *          due to insufficient thrust or adverse conditions.
     * 
     * @note Used in conjunction with airspeed sensors and ARSPD_FBW_MIN
     */
    uint32_t transition_low_airspeed_ms;

    /**
     * @brief Last throttle value when transition was active
     * 
     * @details Stores the throttle setting from the most recent active
     *          transition phase for smooth throttle management during
     *          transition restart or mode changes. Helps prevent sudden
     *          throttle changes that could upset aircraft attitude.
     * 
     * @note Normalized throttle value (0.0 to 1.0 range typically)
     */
    float last_throttle;

    /**
     * @brief Timestamp of last fixed-wing control mode
     * 
     * @details Records when the aircraft was last in fixed-wing control
     *          mode, used for smooth transitions and control authority
     *          blending calculations. Helps determine appropriate control
     *          blending ratios during transition phases.
     * 
     * @see last_fw_nav_pitch_cd for associated pitch angle storage
     */
    uint32_t last_fw_mode_ms;
    
    /**
     * @brief Last fixed-wing navigation pitch angle in centidegrees
     * 
     * @details Stores the navigation pitch command from the most recent
     *          fixed-wing control mode for smooth attitude transitions.
     *          Used to blend between multirotor and fixed-wing pitch
     *          authority during transition phases.
     * 
     * @note Centidegree units (100 = 1 degree) for precision
     * @see set_last_fw_pitch() for value storage mechanism
     */
    int32_t last_fw_nav_pitch_cd;

    /**
     * @brief Tiltrotor tilt angle when airspeed target achieved
     * 
     * @details Records the tiltrotor mechanism angle (if equipped) when
     *          the airspeed wait phase completes. Used for coordinated
     *          tiltrotor and motor management during transition progression.
     *          Enables smooth tilt progression during timed handoff phase.
     * 
     * @note Only relevant for aircraft with tiltrotor mechanisms
     * @warning Must be coordinated with motor tilt timing for stability
     */
    float airspeed_reached_tilt;

    /**
     * @brief Forced transition completion flag
     * 
     * @details Boolean flag indicating whether the current transition
     *          was completed via force_transition_complete() rather than
     *          natural progression through the state machine. Used for
     *          logging and diagnostic purposes to identify emergency
     *          or timeout-driven transition completions.
     * 
     * @note Set to true by force_transition_complete(), cleared on restart()
     * @warning Forced transitions may bypass safety checks
     */
    bool in_forced_transition;

};

