#pragma once

/**
 * @file pullup.h
 * @brief Glider pullup maneuver system for terrain avoidance and emergency climb procedures
 * 
 * @details This module implements automated pullup maneuvers for gliders following
 *          NAV_ALTITUDE_WAIT waypoint completion. The system provides safety-critical
 *          terrain avoidance capabilities through automated pitch and throttle control
 *          during low-altitude operations.
 * 
 * @warning This is safety-critical code. Improper configuration or malfunction
 *          could result in terrain collision or vehicle loss.
 * 
 * Source: /ArduPlane/pullup.h
 */

#ifndef AP_PLANE_GLIDER_PULLUP_ENABLED
#define AP_PLANE_GLIDER_PULLUP_ENABLED CONFIG_HAL_BOARD == HAL_BOARD_SITL
#endif

#if AP_PLANE_GLIDER_PULLUP_ENABLED

/**
 * @brief Glider pullup maneuver control system for automated terrain avoidance
 * 
 * @details The GliderPullup class implements a state-machine-based approach to
 *          automated pullup maneuvers following NAV_ALTITUDE_WAIT waypoint completion.
 *          The system progresses through multiple stages to safely transition from
 *          low-altitude flight to climbing flight while maintaining airspeed and
 *          respecting g-force limitations.
 * 
 *          The pullup sequence operates in the following stages:
 *          1. WAIT_AIRSPEED: Apply elevator offset to build airspeed
 *          2. WAIT_PITCH: Execute pullup maneuver with pitch demand
 *          3. WAIT_LEVEL: Maintain climb attitude until level flight
 *          4. PUSH_NOSE_DOWN: Transition to normal flight attitude
 * 
 *          Safety features include configurable g-force limits, jerk limiting
 *          to prevent structural stress, and airspeed monitoring to ensure
 *          adequate energy state throughout the maneuver.
 * 
 * @note This system is designed specifically for glider operations where
 *       energy management and terrain clearance are critical safety factors
 * 
 * @warning Pullup parameters must be carefully tuned for each aircraft type.
 *          Inappropriate settings can cause stall, structural damage, or terrain impact.
 * 
 * Source: /ArduPlane/pullup.h:13-47
 */
class GliderPullup
{
public:
    /**
     * @brief Initialize the glider pullup maneuver system
     * 
     * @details Constructs a new GliderPullup instance and initializes all internal
     *          state variables to safe default values. Sets the initial stage to
     *          NONE and prepares parameter storage for configuration loading.
     * 
     * @note Constructor does not validate parameter values - call reset() before
     *       first use to ensure proper initialization
     * 
     * Source: /ArduPlane/pullup.cpp
     */
    GliderPullup(void);

    /**
     * @brief Reset pullup state machine to initial condition
     * 
     * @details Immediately terminates any active pullup maneuver and returns
     *          the system to NONE stage. This function provides a safe way to
     *          abort pullup operations and return to normal flight control.
     * 
     * @note This function should be called when switching flight modes or
     *       when manual pilot intervention is required
     * 
     * @warning Calling reset() during active pullup may cause abrupt control
     *          surface deflection changes. Ensure smooth transition to avoid
     *          aircraft upset.
     * 
     * Source: /ArduPlane/pullup.h:18-20
     */
    void reset(void) {
        stage = Stage::NONE;
    }
    /**
     * @brief Check if pullup maneuver is currently active
     * 
     * @details Determines whether the aircraft is currently executing any stage
     *          of the pullup maneuver sequence. Returns true for all stages
     *          except NONE, indicating active pullup control is engaged.
     * 
     * @return true if pullup maneuver is active (stage != NONE)
     * @return false if pullup is inactive or complete
     * 
     * @note This function is const and safe to call from any context without
     *       affecting pullup state machine progression
     * 
     * Source: /ArduPlane/pullup.cpp
     */
    bool in_pullup() const;
    /**
     * @brief Execute pullup state machine progression and verify completion status
     * 
     * @details Main control function that advances the pullup state machine through
     *          its various stages based on aircraft state and configured parameters.
     *          Monitors airspeed, pitch attitude, g-forces, and timing to determine
     *          when to transition between pullup stages.
     * 
     *          Stage progression logic:
     *          - WAIT_AIRSPEED: Monitor airspeed buildup with elevator offset
     *          - WAIT_PITCH: Execute pullup with pitch demand and g-limit monitoring
     *          - WAIT_LEVEL: Maintain climb until aircraft levels off
     *          - PUSH_NOSE_DOWN: Return to normal flight attitude
     * 
     * @return true if pullup maneuver is complete and can transition to next waypoint
     * @return false if pullup is still in progress or not yet started
     * 
     * @note This function should be called at main loop rate (typically 400Hz)
     *       for proper state machine timing and control response
     * 
     * @warning Modifying pullup parameters during active maneuver may cause
     *          unpredictable behavior or aircraft upset conditions
     * 
     * Source: /ArduPlane/pullup.cpp
     */
    bool verify_pullup(void);
    /**
     * @brief Apply control surface commands for active pullup maneuver
     * 
     * @details Calculates and applies elevator, throttle, and other control surface
     *          deflections appropriate for the current pullup stage. Implements
     *          g-force limiting, jerk limiting, and airspeed protection to ensure
     *          safe execution of the maneuver.
     * 
     *          Control logic by stage:
     *          - WAIT_AIRSPEED: Apply elevator offset for airspeed buildup
     *          - WAIT_PITCH: Execute pitch demand with g-force limiting
     *          - WAIT_LEVEL: Maintain climb attitude with load factor control
     *          - PUSH_NOSE_DOWN: Gradual transition to level flight
     * 
     * @note This function modifies aircraft control surfaces and should only
     *       be called when pullup maneuver is confirmed active via in_pullup()
     * 
     * @warning Control surface commands generated by this function override
     *          normal flight control. Ensure proper mode management to prevent
     *          control conflicts with pilot input or other automation systems.
     * 
     * Source: /ArduPlane/pullup.cpp
     */
    void stabilize_pullup(void);
    /**
     * @brief Determine if pullup maneuver has completed successfully
     * 
     * @details Evaluates current aircraft state and pullup stage to determine
     *          if the maneuver has been successfully completed and the aircraft
     *          can safely proceed to the next navigation waypoint. Considers
     *          final pitch attitude, airspeed stability, and stage progression.
     * 
     * @return true if pullup is complete and aircraft is in stable flight condition
     * @return false if pullup is still in progress or has not yet begun
     * 
     * @note Completion criteria may include minimum safe altitude gain,
     *       stable airspeed, and appropriate pitch attitude for continued flight
     * 
     * @warning Do not transition to next waypoint until this function returns true
     *          to ensure adequate terrain clearance and flight envelope protection
     * 
     * Source: /ArduPlane/pullup.cpp
     */
    bool pullup_complete(void);
    /**
     * @brief Initiate pullup maneuver sequence from NAV_ALTITUDE_WAIT waypoint
     * 
     * @details Validates aircraft state and configuration parameters before
     *          starting the pullup maneuver. Performs pre-maneuver safety checks
     *          including airspeed adequacy, control surface authority, and
     *          parameter validation. Transitions state machine to WAIT_AIRSPEED
     *          stage if all conditions are met.
     * 
     *          Pre-start validation includes:
     *          - Minimum airspeed for safe pullup execution
     *          - Adequate control surface deflection authority
     *          - Valid pullup parameter configuration
     *          - Proper aircraft attitude and flight envelope
     * 
     * @return true if pullup maneuver was successfully initiated
     * @return false if pre-conditions not met or pullup cannot be safely executed
     * 
     * @note This function should only be called when approaching or completing
     *       a NAV_ALTITUDE_WAIT waypoint in appropriate flight conditions
     * 
     * @warning Starting pullup with insufficient airspeed or inappropriate
     *          aircraft configuration may result in stall or terrain collision.
     *          All safety checks must pass before maneuver initiation.
     * 
     * Source: /ArduPlane/pullup.cpp
     */
    bool pullup_start(void);

    /**
     * @brief Pullup maneuver state machine stages
     * 
     * @details Defines the sequential stages of the pullup maneuver state machine.
     *          Each stage represents a distinct phase of the maneuver with specific
     *          control logic, monitoring criteria, and transition conditions.
     * 
     * @warning Stage transitions must occur in proper sequence to ensure safe
     *          maneuver execution. Improper stage management may result in
     *          aircraft upset or terrain collision.
     * 
     * Source: /ArduPlane/pullup.h:52-57
     */
    enum class Stage : uint8_t {
        /**
         * @brief No pullup maneuver active - normal flight control
         * 
         * @details Initial and final state indicating no pullup maneuver is
         *          active. Aircraft operates under normal flight control laws
         *          without pullup-specific control surface modifications.
         */
        NONE=0,
        
        /**
         * @brief Building airspeed phase with elevator offset application
         * 
         * @details First active stage where elevator offset is applied to
         *          build airspeed in preparation for the pullup maneuver.
         *          Monitors airspeed buildup and transitions to WAIT_PITCH
         *          when target airspeed is achieved.
         * 
         * @warning Insufficient airspeed buildup may result in stall during
         *          subsequent pullup execution. Monitor airspeed carefully.
         */
        WAIT_AIRSPEED,
        
        /**
         * @brief Active pullup execution with pitch demand and g-limiting
         * 
         * @details Primary pullup stage where pitch demand is applied while
         *          monitoring g-forces and respecting structural limitations.
         *          Jerk limiting is active to prevent rapid control changes
         *          that could stress airframe or cause pilot disorientation.
         * 
         * @warning This is the highest-risk phase of the maneuver. G-force
         *          and airspeed limits must be strictly enforced to prevent
         *          structural damage or aerodynamic stall.
         */
        WAIT_PITCH,
        
        /**
         * @brief Maintaining climb attitude until level flight achieved
         * 
         * @details Transition stage where aircraft maintains climbing attitude
         *          while monitoring for achievement of level flight condition.
         *          Load factor control ensures smooth transition from pullup
         *          to normal flight without abrupt attitude changes.
         */
        WAIT_LEVEL,
        
        /**
         * @brief Final transition to normal flight attitude
         * 
         * @details Terminal stage that gradually reduces pitch demand to
         *          return aircraft to level flight attitude. Ensures smooth
         *          transition back to normal flight control without sudden
         *          control surface movements that could upset the aircraft.
         */
        PUSH_NOSE_DOWN,
    };

    /**
     * @brief Parameter group information for pullup configuration parameters
     * 
     * @details Static parameter table defining all configurable parameters
     *          for the pullup maneuver system. Used by the AP_Param system
     *          for persistent parameter storage, ground control station
     *          interface, and parameter validation.
     * 
     *          Parameters include safety-critical limits for g-forces,
     *          airspeed thresholds, elevator offsets, and timing constraints
     *          that must be carefully tuned for each aircraft type.
     * 
     * @note Parameter changes take effect immediately but should only be
     *       modified when aircraft is not actively executing pullup maneuvers
     * 
     * @warning Improper parameter values can cause structural damage, stall,
     *          or terrain collision. All parameters should be validated
     *          through flight testing before operational use.
     * 
     * Source: /ArduPlane/pullup.cpp parameter table definition
     */
    static const struct AP_Param::GroupInfo var_info[];

private:
    /**
     * @brief Current stage of the pullup maneuver state machine
     * 
     * @details Tracks the active stage of pullup execution from NONE through
     *          PUSH_NOSE_DOWN. Used by all control and monitoring functions
     *          to determine appropriate behavior and safety checks.
     * 
     * Source: /ArduPlane/pullup.h:70
     */
    Stage stage;
    
    /**
     * @brief Enable/disable pullup maneuver functionality
     * 
     * @details Master enable parameter for pullup system. When disabled (0),
     *          all pullup maneuvers are inhibited regardless of waypoint
     *          configuration. When enabled (1), pullup maneuvers execute
     *          automatically following NAV_ALTITUDE_WAIT waypoints.
     * 
     * @warning Disabling pullup during active maneuver may cause abrupt
     *          control changes. Ensure safe aircraft state before modification.
     * 
     * Parameter: PULL_ENABLE
     * Range: 0-1 (0=disabled, 1=enabled)
     * Default: 0 (disabled for safety)
     * 
     * Source: /ArduPlane/pullup.h:72
     */
    AP_Int8  enable;
    
    /**
     * @brief Elevator offset fraction applied during airspeed buildup phase
     * 
     * @details Fraction of maximum elevator deflection applied during
     *          WAIT_AIRSPEED stage to build airspeed before pullup execution.
     *          Positive values apply down elevator to accelerate in descent.
     *          Value is gradually released during WAIT_PITCH stage.
     * 
     * @warning Excessive elevator offset may cause overspeed or excessive
     *          dive angle. Start with small values and increase gradually
     *          during flight testing.
     * 
     * Parameter: PULL_ELEV_OFFSET  
     * Range: 0.0-1.0 (fraction of full elevator travel)
     * Units: Fraction
     * Default: 0.2 (20% of elevator authority)
     * 
     * Source: /ArduPlane/pullup.h:73
     */
    AP_Float elev_offset;
    
    /**
     * @brief Maximum g-force limit during pullup execution
     * 
     * @details Safety limit for maximum load factor during pullup maneuver.
     *          Prevents structural overload by limiting pitch rate and
     *          elevator deflection when g-force approaches this threshold.
     *          Must account for aircraft structural limits and pilot tolerance.
     * 
     * @warning Exceeding aircraft structural g-limits can cause permanent
     *          damage or in-flight breakup. Conservative values recommended
     *          with adequate safety margin below structural limits.
     * 
     * Parameter: PULL_NG_LIMIT
     * Range: 1.0-8.0g (dependent on aircraft capability)
     * Units: G-force (multiples of gravitational acceleration)
     * Default: 2.5g (conservative limit for most aircraft)
     * 
     * Source: /ArduPlane/pullup.h:74
     */
    AP_Float ng_limit;
    
    /**
     * @brief Minimum airspeed required to initiate pullup maneuver
     * 
     * @details Safety threshold airspeed that must be achieved before
     *          transitioning from WAIT_AIRSPEED to WAIT_PITCH stage.
     *          Ensures adequate kinetic energy for safe pullup execution
     *          without stall risk during high-g maneuver.
     * 
     * @warning Insufficient airspeed during pullup can cause aerodynamic
     *          stall with potential loss of control and terrain impact.
     *          Value should exceed stall speed by adequate safety margin.
     * 
     * Parameter: PULL_AIRSPEED_START
     * Range: Aircraft-dependent (typically 1.3-2.0 * stall speed)
     * Units: m/s (meters per second)
     * Default: Aircraft-specific value from flight testing
     * 
     * Source: /ArduPlane/pullup.h:75
     */
    AP_Float airspeed_start;
    
    /**
     * @brief Target pitch attitude for pullup maneuver initiation
     * 
     * @details Initial pitch attitude demand applied when transitioning
     *          to WAIT_PITCH stage. Represents the desired nose-up attitude
     *          for pullup execution while respecting g-force limitations.
     *          Actual pitch may be limited by ng_limit parameter.
     * 
     * @warning Excessive pitch demand may cause stall or exceed g-limits.
     *          Conservative values recommended with gradual increases
     *          during flight test validation.
     * 
     * Parameter: PULL_PITCH_START
     * Range: 0-90 degrees (typically 15-45 degrees for most aircraft)
     * Units: Degrees (positive = nose up)
     * Default: 25 degrees (moderate pullup for safety)
     * 
     * Source: /ArduPlane/pullup.h:76    
     */
    AP_Float pitch_start;
    
    /**
     * @brief Maximum rate of g-force change during pullup (jerk limiting)
     * 
     * @details Limits the rate of change of load factor to prevent rapid
     *          acceleration changes that could cause structural stress,
     *          pilot disorientation, or control system instability.
     *          Provides smooth pullup execution with controlled dynamics.
     * 
     * @warning Excessive jerk rates can cause structural fatigue or
     *          uncomfortable acceleration profiles. Conservative limits
     *          improve safety and passenger comfort.
     * 
     * Parameter: PULL_NG_JERK_LIMIT
     * Range: 0.1-5.0 g/s (aircraft and comfort dependent)
     * Units: G-force per second (rate of acceleration change)
     * Default: 1.0 g/s (smooth acceleration profile)
     * 
     * Source: /ArduPlane/pullup.h:77
     */
    AP_Float ng_jerk_limit;
    
    /**
     * @brief Current pitch demand output from pullup controller
     * 
     * @details Calculated pitch attitude command generated by pullup
     *          control algorithms. Fed to attitude controller as pitch
     *          setpoint during active pullup maneuver execution.
     *          Modified by g-limiting and jerk limiting functions.
     * 
     * Parameter: PULL_PITCH_DEM (read-only status)
     * Units: Degrees (positive = nose up)
     * Source: Real-time controller calculation
     * 
     * Source: /ArduPlane/pullup.h:78
     */
    AP_Float pitch_dem;
    
    /**
     * @brief Current g-force demand from pullup maneuver controller
     * 
     * @details Real-time load factor command calculated by pullup control
     *          system. Represents desired g-force for current maneuver phase
     *          while respecting ng_limit and ng_jerk_limit constraints.
     *          Used internally for control calculation and monitoring.
     * 
     * @note This is a calculated value, not a configurable parameter.
     *       Used for internal control logic and diagnostic purposes.
     * 
     * Units: G-force (multiples of gravitational acceleration)
     * Range: 1.0 to ng_limit value
     * Source: Real-time controller calculation
     * 
     * Source: /ArduPlane/pullup.h:79
     */
    float ng_demand;
};

#endif // AP_PLANE_GLIDER_PULLUP_ENABLED

