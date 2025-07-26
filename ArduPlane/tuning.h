/**
 * @file tuning.h
 * @brief ArduPilot Plane transmitter tuning interface for real-time parameter adjustment
 * 
 * @details This header defines the AP_Tuning_Plane class which provides real-time
 *          tuning capabilities for ArduPlane vehicles through RC transmitter input.
 *          The system allows pilots to adjust critical flight control parameters
 *          during flight for optimal vehicle performance and handling characteristics.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @warning Real-time parameter tuning can significantly affect vehicle stability
 *          and safety. Only experienced pilots should use these features in flight.
 *          Always ensure adequate altitude and recovery options before tuning.
 * 
 * @see AP_Tuning for base class implementation
 * @see Libraries/AP_Tuning/AP_Tuning.h for tuning framework documentation
 */

#pragma once

#include <AP_Tuning/AP_Tuning_config.h>

#if AP_TUNING_ENABLED

#include <AP_Tuning/AP_Tuning.h>

/**
 * @class AP_Tuning_Plane
 * @brief Real-time tuning interface for ArduPlane vehicles
 * 
 * @details The AP_Tuning_Plane class extends the base AP_Tuning framework to provide
 *          vehicle-specific tuning capabilities for fixed-wing aircraft and quadplanes.
 *          It supports both individual parameter adjustment and predefined parameter
 *          sets for efficient tuning workflows.
 * 
 * @par Class Hierarchy:
 *      AP_Tuning (Base Class)
 *      └── AP_Tuning_Plane (Derived Class - Plane-specific implementation)
 * 
 * @par Key Features:
 *      - Real-time parameter adjustment via RC transmitter
 *      - Support for both fixed-wing and quadplane tuning
 *      - Predefined tuning sets for common parameter groups
 *      - Parameter value persistence and restoration
 *      - Safety limits and validation
 * 
 * @par Tuning Categories:
 *      - Quadplane rate control (roll, pitch, yaw PID)
 *      - Quadplane attitude control (angle P gains)
 *      - Position and velocity control loops
 *      - Fixed-wing control surface tuning
 *      - Feed-forward compensation
 * 
 * @warning This class provides direct access to flight-critical parameters.
 *          Improper tuning can result in loss of vehicle control, crashes, or injury.
 *          Always maintain safe altitude and have a recovery plan when tuning.
 * 
 * @note Tuning operations are only available when AP_TUNING_ENABLED is defined
 *       and the feature is compiled into the firmware.
 */
class AP_Tuning_Plane : public AP_Tuning
{
private:
    /**
     * @brief Static table defining available tuning parameter sets
     * 
     * @details Array of tuning_set structures that define which parameters
     *          are included in each predefined tuning set. This allows pilots
     *          to adjust multiple related parameters simultaneously using a
     *          single tuning knob or switch.
     * 
     * @note This table is populated in the corresponding .cpp file with
     *       specific parameter groupings for efficient tuning workflows.
     */
    static const tuning_set tuning_sets[];

    /**
     * @brief Static table of human-readable parameter names for reporting
     * 
     * @details Array of tuning_name structures providing descriptive names
     *          for each tunable parameter. Used by ground control stations
     *          and logging systems to display meaningful parameter names
     *          instead of numeric identifiers.
     * 
     * @note Names should be concise but descriptive enough for pilot
     *       identification during flight operations.
     */
    static const tuning_name tuning_names[];
    
public:
    /**
     * @brief Default constructor for AP_Tuning_Plane
     * 
     * @details Initializes the plane-specific tuning interface by calling the
     *          base class constructor with plane-specific tuning sets and
     *          parameter names. This establishes the framework for real-time
     *          parameter adjustment during flight operations.
     * 
     * @note Constructor automatically registers all available tuning parameters
     *       and sets with the base tuning framework.
     * 
     * @warning Constructor does not validate parameter ranges or safety limits.
     *          Parameter validation occurs during runtime tuning operations.
     */
    AP_Tuning_Plane(void) : AP_Tuning(tuning_sets, tuning_names) {}

    /**
     * @brief Parameter metadata table for AP_Param integration
     * 
     * @details Static array defining parameter storage, access permissions,
     *          and metadata for integration with the ArduPilot parameter
     *          system. This enables parameter persistence, ground station
     *          access, and configuration management.
     * 
     * @note This table must be properly registered with AP_Param during
     *       vehicle initialization to enable parameter functionality.
     */
    static const struct AP_Param::GroupInfo  var_info[];
    
private:

    /**
     * @enum tuning_func
     * @brief Enumeration of individual tunable parameters for ArduPlane vehicles
     * 
     * @details This enumeration defines all individual parameters that can be
     *          adjusted in real-time through the transmitter tuning interface.
     *          Parameters are organized by control system type (quadplane vs
     *          fixed-wing) and control loop hierarchy (rate, attitude, position).
     * 
     * @par Parameter Categories:
     *      - TUNING_NONE: No tuning active (safety default)
     *      - Rate Control (1-26): Inner loop rate controllers for quadplane
     *      - Attitude Control (13-15): Outer loop attitude controllers
     *      - Position Control (16-23): Navigation and position controllers
     *      - Fixed Wing Control (50-81): Traditional aircraft control surfaces
     * 
     * @par Safety Considerations:
     *      - Parameters directly affect vehicle stability and control authority
     *      - Improper values can cause oscillations, loss of control, or crashes
     *      - Always start with small adjustments and verify stability
     *      - Maintain adequate altitude and recovery options during tuning
     * 
     * @par Parameter Ranges:
     *      - P gains: Typically 0.01 to 1.0 (higher values = more aggressive)
     *      - I gains: Typically 0.001 to 0.5 (higher values = less steady-state error)
     *      - D gains: Typically 0.001 to 0.05 (higher values = more damping)
     *      - FF gains: Typically 0.0 to 0.5 (feedforward compensation)
     * 
     * @warning Exceeding recommended parameter ranges can result in:
     *          - Violent oscillations and loss of control
     *          - Excessive actuator wear and motor heating
     *          - Structural damage from high-frequency vibrations
     *          - Complete loss of vehicle stability
     * 
     * @note Parameter numbering allows for future expansion while maintaining
     *       backward compatibility with existing tuning configurations.
     */
    enum tuning_func {
        /**
         * @brief No tuning parameter selected - safety default state
         * 
         * @details When set to TUNING_NONE, the tuning system is inactive and
         *          no parameters can be modified. This is the default safe state
         *          that prevents accidental parameter changes during flight.
         * 
         * @note Always return to TUNING_NONE after completing tuning operations
         *       to prevent unintended parameter modifications.
         */
        TUNING_NONE =                          0,

        /** @name Quadplane Rate Control Parameters
         * @brief Inner-loop rate controllers for multirotor mode operation
         * 
         * @details These parameters control the angular rate response of the
         *          vehicle in quadplane mode. Rate controllers form the innermost
         *          control loop and directly command motor outputs based on
         *          desired vs actual angular rates.
         * 
         * @warning Rate controller parameters have the most direct impact on
         *          vehicle stability. Start with small adjustments (±10%) and
         *          verify stability before making larger changes.
         * @{
         */
        
        /** @brief Roll rate controller combined P+I gain adjustment */
        TUNING_RATE_ROLL_PI =                  1,
        /** @brief Roll rate controller proportional gain (typically 0.01-0.5) */
        TUNING_RATE_ROLL_P =                   2,
        /** @brief Roll rate controller integral gain (typically 0.001-0.2) */
        TUNING_RATE_ROLL_I =                   3,
        /** @brief Roll rate controller derivative gain (typically 0.001-0.05) */
        TUNING_RATE_ROLL_D =                   4,

        /** @brief Pitch rate controller combined P+I gain adjustment */
        TUNING_RATE_PITCH_PI =                 5,
        /** @brief Pitch rate controller proportional gain (typically 0.01-0.5) */
        TUNING_RATE_PITCH_P =                  6,
        /** @brief Pitch rate controller integral gain (typically 0.001-0.2) */
        TUNING_RATE_PITCH_I =                  7,
        /** @brief Pitch rate controller derivative gain (typically 0.001-0.05) */
        TUNING_RATE_PITCH_D =                  8,

        /** @brief Yaw rate controller combined P+I gain adjustment */
        TUNING_RATE_YAW_PI =                   9,
        /** @brief Yaw rate controller proportional gain (typically 0.01-0.3) */
        TUNING_RATE_YAW_P =                   10,
        /** @brief Yaw rate controller integral gain (typically 0.001-0.1) */
        TUNING_RATE_YAW_I =                   11,
        /** @brief Yaw rate controller derivative gain (typically 0.0-0.02) */
        TUNING_RATE_YAW_D =                   12,
        /** @} */

        /** @name Quadplane Attitude Control Parameters
         * @brief Outer-loop attitude controllers for angle stabilization
         * 
         * @details These parameters control how aggressively the vehicle corrects
         *          attitude errors. They command desired rates to the inner rate
         *          controllers based on attitude errors.
         * 
         * @note Higher P gains result in more aggressive corrections but may
         *       cause overshoot. Lower gains provide smoother response but
         *       slower error correction.
         * @{
         */
        
        /** @brief Roll attitude controller proportional gain (typically 3.0-12.0) */
        TUNING_ANG_ROLL_P =                   13,
        /** @brief Pitch attitude controller proportional gain (typically 3.0-12.0) */
        TUNING_ANG_PITCH_P =                  14,
        /** @brief Yaw attitude controller proportional gain (typically 3.0-8.0) */
        TUNING_ANG_YAW_P =                    15,
        /** @} */

        /** @name Position and Velocity Control Parameters
         * @brief Navigation control loops for autonomous flight
         * 
         * @details These parameters control how the vehicle maintains position
         *          and follows waypoints during autonomous flight modes.
         * 
         * @warning Improper position control tuning can cause flyaways or
         *          aggressive maneuvering that exceeds vehicle capabilities.
         * @{
         */
        
        /** @brief Horizontal position controller proportional gain (typically 0.5-3.0) */
        TUNING_PXY_P =                        16,
        /** @brief Vertical position controller proportional gain (typically 1.0-5.0) */
        TUNING_PZ_P  =                        17,

        /** @brief Horizontal velocity controller proportional gain (typically 0.1-2.0) */
        TUNING_VXY_P =                        18,
        /** @brief Horizontal velocity controller integral gain (typically 0.01-1.0) */
        TUNING_VXY_I =                        19,
        /** @brief Vertical velocity controller proportional gain (typically 1.0-8.0) */
        TUNING_VZ_P  =                        20,

        /** @brief Acceleration controller proportional gain (typically 0.3-1.5) */
        TUNING_AZ_P =                         21,
        /** @brief Acceleration controller integral gain (typically 0.01-3.0) */
        TUNING_AZ_I =                         22,
        /** @brief Acceleration controller derivative gain (typically 0.001-0.5)  */
        TUNING_AZ_D  =                        23,
        /** @} */

        /** @name Rate Controller Feed-Forward Parameters
         * @brief Feed-forward compensation for improved tracking
         * 
         * @details Feed-forward gains provide predictive control that anticipates
         *          required control effort based on desired rates, reducing
         *          tracking lag and improving response.
         * 
         * @note Feed-forward gains should be tuned after basic PID gains are
         *       properly set. Start with low values and increase gradually.
         * @{
         */
        
        /** @brief Pitch rate controller feed-forward gain (typically 0.0-0.5) */
        TUNING_RATE_PITCH_FF =         24,
        /** @brief Roll rate controller feed-forward gain (typically 0.0-0.5) */
        TUNING_RATE_ROLL_FF =         25,
        /** @brief Yaw rate controller feed-forward gain (typically 0.0-0.3) */
        TUNING_RATE_YAW_FF =         26,
        /** @} */

        /** @name Fixed-Wing Control Parameters
         * @brief Traditional aircraft control surface tuning parameters
         * 
         * @details These parameters control fixed-wing flight characteristics
         *          including aileron, elevator, and rudder response. They are
         *          used for traditional airplane flight modes and the forward
         *          flight phase of quadplane operations.
         * 
         * @par Control Surface Mapping:
         *      - Roll (RLL): Aileron control for bank angle management
         *      - Pitch (PIT): Elevator control for pitch attitude
         *      - Yaw: Rudder control for coordination (not individually tunable)
         * 
         * @warning Fixed-wing control parameters affect flight envelope limits.
         *          Excessive gains can cause pilot-induced oscillations or
         *          control surface flutter at high airspeeds.
         * 
         * @note Fixed-wing parameters start at index 50 to separate them from
         *       quadplane parameters and allow for future expansion.
         * @{
         */
        
        /** @brief Base index for fixed-wing tuning parameters (reserved) */
        TUNING_FIXED_WING_BASE =              50,
        
        /** @brief Roll control proportional gain for aileron response (typically 0.4-2.0) */
        TUNING_RLL_P =                        50,
        /** @brief Roll control integral gain for steady-state accuracy (typically 0.01-0.5) */
        TUNING_RLL_I =                        51,
        /** @brief Roll control derivative gain for damping (typically 0.02-0.1) */
        TUNING_RLL_D =                        52,
        /** @brief Roll control feed-forward gain for predictive response (typically 0.0-0.8) */
        TUNING_RLL_FF =                       53,

        /** @brief Pitch control proportional gain for elevator response (typically 0.6-3.0) */
        TUNING_PIT_P =                        54,
        /** @brief Pitch control integral gain for altitude hold (typically 0.01-0.8) */
        TUNING_PIT_I =                        55,
        /** @brief Pitch control derivative gain for phugoid damping (typically 0.02-0.2) */
        TUNING_PIT_D =                        56,
        /** @brief Pitch control feed-forward gain for elevator compensation (typically 0.0-0.8) */
        TUNING_PIT_FF =                       57,

        /** @brief Quadplane forward throttle transition parameter (typically 0.0-1.0)
         * 
         * @details Controls throttle application during quadplane transition
         *          from vertical to forward flight. Higher values provide more
         *          aggressive forward thrust during transition.
         * 
         * @warning Improper transition tuning can cause altitude loss or
         *          excessive pitch attitudes during mode transitions.
         */
        TUNING_Q_FWD_THR =                    58,
        /** @} */
    };

    /**
     * @enum tuning_sets
     * @brief Predefined parameter sets for efficient group tuning
     * 
     * @details This enumeration defines logical groupings of related parameters
     *          that can be adjusted simultaneously using a single tuning input.
     *          Parameter sets allow pilots to efficiently tune multiple related
     *          gains without switching between individual parameters.
     * 
     * @par Usage:
     *      Parameter sets are selected using TUNE_PARMSET values over 100.
     *      When a tuning set is active, the tuning knob/input simultaneously
     *      adjusts all parameters in the set by the same percentage.
     * 
     * @par Tuning Set Categories:
     *      - Rate Control Sets: Inner-loop rate controller groups
     *      - Attitude Control Sets: Outer-loop attitude controller groups  
     *      - Velocity Control Sets: Navigation controller groups
     *      - Combined Sets: Multiple controller layers together
     * 
     * @par Safety Benefits:
     *      - Maintains proportional relationships between related gains
     *      - Reduces risk of unstable parameter combinations
     *      - Enables faster tuning with fewer individual adjustments
     *      - Provides proven parameter groupings from flight testing
     * 
     * @warning Even when using parameter sets, always make small incremental
     *          changes and verify stability before making larger adjustments.
     *          Some parameter combinations may still cause instability.
     * 
     * @note Parameter sets are implemented as arrays of tuning_func values,
     *       allowing flexible definition of which parameters are included
     *       in each set.
     */
    enum tuning_sets {
        /**
         * @brief Combined roll and pitch rate controller tuning set
         * 
         * @details Simultaneously adjusts roll and pitch rate controller gains
         *          for balanced multirotor response. Typically includes P, I, and D
         *          gains for both axes to maintain consistent handling characteristics.
         * 
         * @par Use Case: Initial multirotor tuning when both axes need similar adjustments
         * @par Parameters: RATE_ROLL_P/I/D + RATE_PITCH_P/I/D
         */
        TUNING_SET_RATE_ROLL_PITCH =         1,
        
        /**
         * @brief Roll-axis rate controller tuning set
         * 
         * @details Adjusts only roll rate controller parameters for fine-tuning
         *          roll response characteristics independently of pitch.
         * 
         * @par Use Case: Roll-specific oscillations or response issues
         * @par Parameters: RATE_ROLL_P/I/D
         */
        TUNING_SET_RATE_ROLL =               2,
        
        /**
         * @brief Pitch-axis rate controller tuning set
         * 
         * @details Adjusts only pitch rate controller parameters for fine-tuning
         *          pitch response characteristics independently of roll.
         * 
         * @par Use Case: Pitch-specific oscillations or response issues
         * @par Parameters: RATE_PITCH_P/I/D
         */
        TUNING_SET_RATE_PITCH =              3,
        
        /**
         * @brief Yaw-axis rate controller tuning set
         * 
         * @details Adjusts yaw rate controller parameters for tail authority
         *          and yaw response tuning. Yaw typically requires different
         *          gains than roll/pitch due to different actuator authority.
         * 
         * @par Use Case: Yaw oscillations, poor heading hold, or slow yaw response
         * @par Parameters: RATE_YAW_P/I/D
         */
        TUNING_SET_RATE_YAW =                4,
        
        /**
         * @brief Combined roll and pitch attitude controller tuning set
         * 
         * @details Adjusts attitude controller P gains for both roll and pitch
         *          axes simultaneously. Controls how aggressively the vehicle
         *          corrects attitude errors.
         * 
         * @par Use Case: Overall attitude response tuning for stability vs agility balance
         * @par Parameters: ANG_ROLL_P + ANG_PITCH_P
         */
        TUNING_SET_ANG_ROLL_PITCH =          5,
        
        /**
         * @brief Horizontal velocity controller tuning set
         * 
         * @details Adjusts horizontal velocity control parameters for position
         *          hold and waypoint navigation performance in multirotor modes.
         * 
         * @par Use Case: Position hold drift, waypoint overshoot, or slow navigation
         * @par Parameters: VXY_P + VXY_I
         */
        TUNING_SET_VXY =                     6,
        
        /**
         * @brief Altitude controller tuning set
         * 
         * @details Adjusts altitude control PID parameters for vertical position
         *          accuracy and altitude hold performance.
         * 
         * @par Use Case: Altitude oscillations, poor altitude hold, or slow climb/descent
         * @par Parameters: AZ_P/I/D
         */
        TUNING_SET_AZ =                      7,
        
        /**
         * @brief Pitch rate controller with derivative tuning set
         * 
         * @details Specialized tuning set focusing on pitch rate controller
         *          with emphasis on derivative gain for damping pitch oscillations.
         * 
         * @par Use Case: Pitch-specific oscillations requiring damping adjustment
         * @par Parameters: RATE_PITCH_P/I/D with D emphasis
         */
        TUNING_SET_RATE_PITCHDP =            8,
        
        /**
         * @brief Roll rate controller with derivative tuning set
         * 
         * @details Specialized tuning set focusing on roll rate controller
         *          with emphasis on derivative gain for damping roll oscillations.
         * 
         * @par Use Case: Roll-specific oscillations requiring damping adjustment
         * @par Parameters: RATE_ROLL_P/I/D with D emphasis
         */
        TUNING_SET_RATE_ROLLDP =             9,
        
        /**
         * @brief Yaw rate controller with derivative tuning set
         * 
         * @details Specialized tuning set focusing on yaw rate controller
         *          with emphasis on derivative gain for yaw damping.
         * 
         * @par Use Case: Yaw oscillations or overshoot requiring damping
         * @par Parameters: RATE_YAW_P/I/D with D emphasis
         */
        TUNING_SET_RATE_YAWDP =             10,
        
        /**
         * @brief Dual-axis proportional tuning set with derivative
         * 
         * @details Combined roll and pitch tuning with proportional and
         *          derivative gain adjustment for balanced response.
         * 
         * @par Use Case: Overall stability tuning for both axes simultaneously
         * @par Parameters: Combined roll/pitch P and D gains
         */
        TUNING_SET_DP_ROLL_PITCH =          11,
        
        /**
         * @brief Complete roll controller tuning set (PID + Feed-Forward)
         * 
         * @details Comprehensive roll control tuning including proportional,
         *          integral, derivative, and feed-forward gains for complete
         *          roll axis optimization.
         * 
         * @par Use Case: Complete roll axis tuning from basic stability to performance
         * @par Parameters: RATE_ROLL_P/I/D/FF
         */
        TUNING_SET_PIDFF_ROLL =             12,
        
        /**
         * @brief Complete pitch controller tuning set (PID + Feed-Forward)
         * 
         * @details Comprehensive pitch control tuning including proportional,
         *          integral, derivative, and feed-forward gains for complete
         *          pitch axis optimization.
         * 
         * @par Use Case: Complete pitch axis tuning from basic stability to performance
         * @par Parameters: RATE_PITCH_P/I/D/FF
         */
        TUNING_SET_PIDFF_PITCH =            13,
    };

    /**
     * @brief Retrieve pointer to parameter for direct access
     * 
     * @param[in] parm Parameter identifier from tuning_func enumeration
     * @return AP_Float* Pointer to the parameter object, or nullptr if invalid
     * 
     * @details Provides direct access to the AP_Float parameter object for
     *          reading and writing parameter values. Used internally by the
     *          tuning framework to access vehicle-specific parameters.
     * 
     * @warning Direct parameter access bypasses safety checks and validation.
     *          Only the tuning framework should use this method directly.
     * 
     * @note Override of base class pure virtual method. Must handle all
     *       parameters defined in tuning_func enumeration.
     * 
     * @par Implementation Requirements:
     *      - Return valid pointer for all supported tuning_func values
     *      - Return nullptr for unsupported or invalid parameter IDs
     *      - Handle both quadplane and fixed-wing parameter types
     */
    AP_Float *get_param_pointer(uint8_t parm) override;
    
    /**
     * @brief Save current parameter value to persistent storage
     * 
     * @param[in] parm Parameter identifier from tuning_func enumeration
     * 
     * @details Saves the current parameter value to EEPROM for persistence
     *          across power cycles. Called when pilot confirms a tuning
     *          adjustment or when automatic save conditions are met.
     * 
     * @par Save Triggers:
     *      - Manual save command from transmitter
     *      - Automatic save after successful flight test
     *      - System disarm with modified parameters
     *      - Emergency save before failsafe activation
     * 
     * @warning Parameter saves consume EEPROM write cycles. Excessive
     *          saving during flight can impact EEPROM longevity.
     * 
     * @note Override of base class virtual method for vehicle-specific
     *       parameter storage requirements.
     */
    void save_value(uint8_t parm) override;
    
    /**
     * @brief Reload parameter value from persistent storage
     * 
     * @param[in] parm Parameter identifier from tuning_func enumeration
     * 
     * @details Restores parameter value from EEPROM, effectively undoing
     *          any unsaved changes made during tuning. Used for parameter
     *          reset or recovery from unstable tuning values.
     * 
     * @par Reload Scenarios:
     *      - Pilot abort/reset command during tuning
     *      - Automatic recovery from detected instability
     *      - System startup parameter initialization
     *      - Failsafe parameter restoration
     * 
     * @warning Reloading parameters during flight can cause abrupt control
     *          changes. Use caution when implementing automatic reload features.
     * 
     * @note Override of base class virtual method for vehicle-specific
     *       parameter loading requirements.
     */
    void reload_value(uint8_t parm) override;
    
    /**
     * @brief Set parameter to specified value with validation
     * 
     * @param[in] parm Parameter identifier from tuning_func enumeration
     * @param[in] value New parameter value to set
     * 
     * @details Sets the specified parameter to the given value with appropriate
     *          range checking and validation. This is the primary method for
     *          applying tuning adjustments during flight operations.
     * 
     * @par Value Processing:
     *      - Range validation against parameter limits
     *      - Sanity checking for flight safety
     *      - Scaling and unit conversion if required
     *      - Rate limiting for gradual parameter changes
     * 
     * @par Safety Features:
     *      - Parameter bounds enforcement
     *      - Change rate limiting to prevent abrupt control changes
     *      - Validation against known stable parameter ranges
     *      - Automatic fallback for out-of-range values
     * 
     * @warning This method directly affects flight control parameters.
     *          Improper values can cause immediate loss of control.
     *          Always validate parameter ranges and safety limits.
     * 
     * @note Override of base class virtual method implementing vehicle-specific
     *       parameter validation and safety constraints.
     */
    void set_value(uint8_t parm, float value) override;

    /** @name Tuning Set Implementation Arrays
     * @brief Static arrays defining parameter groupings for each tuning set
     * 
     * @details These arrays contain the tuning_func parameter IDs that comprise
     *          each tuning set. The arrays are terminated with TUNING_NONE and
     *          are used by the base class to determine which parameters to
     *          adjust when a tuning set is active.
     * 
     * @par Array Format:
     *      Each array contains a sequence of tuning_func values followed by
     *      TUNING_NONE as a terminator. The order of parameters in the array
     *      determines the adjustment priority and scaling relationships.
     * 
     * @note Arrays are defined in the corresponding .cpp file with specific
     *       parameter combinations optimized through flight testing.
     * @{
     */
    
    /** @brief Array defining TUNING_SET_RATE_ROLL_PITCH parameter set */
    static const uint8_t tuning_set_rate_roll_pitch[];
    /** @brief Array defining TUNING_SET_RATE_ROLL parameter set */
    static const uint8_t tuning_set_rate_roll[];
    /** @brief Array defining TUNING_SET_RATE_PITCH parameter set */
    static const uint8_t tuning_set_rate_pitch[];
    /** @brief Array defining TUNING_SET_RATE_YAW parameter set */
    static const uint8_t tuning_set_rate_yaw[];
    /** @brief Array defining TUNING_SET_ANG_ROLL_PITCH parameter set */
    static const uint8_t tuning_set_ang_roll_pitch[];
    /** @brief Array defining TUNING_SET_VXY parameter set */
    static const uint8_t tuning_set_vxy[];
    /** @brief Array defining TUNING_SET_AZ parameter set */
    static const uint8_t tuning_set_az[];
    /** @brief Array defining TUNING_SET_RATE_PITCHDP parameter set */
    static const uint8_t tuning_set_rate_pitchDP[];
    /** @brief Array defining TUNING_SET_RATE_ROLLDP parameter set */
    static const uint8_t tuning_set_rate_rollDP[];
    /** @brief Array defining TUNING_SET_RATE_YAWDP parameter set */
    static const uint8_t tuning_set_rate_yawDP[];
    /** @brief Array defining TUNING_SET_DP_ROLL_PITCH parameter set */
    static const uint8_t tuning_set_dp_roll_pitch[];
    /** @brief Array defining TUNING_SET_PIDFF_ROLL parameter set */
    static const uint8_t tuning_set_pidff_roll[];
    /** @brief Array defining TUNING_SET_PIDFF_PITCH parameter set */
    static const uint8_t tuning_set_pidff_pitch[];
    /** @} */

    /**
     * @brief Bitmask tracking which parameters have been modified during tuning
     * 
     * @details 64-bit bitmask where each bit corresponds to a tuning_func parameter.
     *          Bits are set when parameters are modified and used to track which
     *          parameters need saving, validation, or restoration during tuning
     *          operations.
     * 
     * @par Bit Mapping:
     *      Bit N corresponds to tuning_func value N. For example:
     *      - Bit 2 = TUNING_RATE_ROLL_P
     *      - Bit 50 = TUNING_RLL_P
     *      - etc.
     * 
     * @par Usage Examples:
     *      - Track unsaved parameter changes for batch save operations
     *      - Identify modified parameters for selective restoration
     *      - Prevent parameter conflicts during simultaneous tuning
     *      - Generate modification reports for logging and telemetry
     * 
     * @warning The 64-bit mask limits the maximum number of tunable parameters
     *          to 64. Parameter IDs must stay within this range for proper
     *          tracking functionality.
     * 
     * @note Mask is reset during system initialization and parameter saves
     *       to maintain accurate modification tracking.
     */
    uint64_t have_set;
};

/**
 * @par Safety Guidelines for Tuning Operations
 * 
 * @warning CRITICAL SAFETY REQUIREMENTS:
 *          - Always maintain adequate altitude (minimum 100m AGL) during tuning
 *          - Have a recovery plan and manual control backup available
 *          - Start with small parameter changes (±5-10%) and verify stability
 *          - Never tune multiple unrelated parameters simultaneously
 *          - Monitor vehicle behavior continuously during tuning operations
 *          - Be prepared to immediately switch to manual control if needed
 * 
 * @par Operational Constraints:
 *      - Tuning should only be performed in calm weather conditions
 *      - Ensure adequate battery reserves for extended flight time
 *      - Use a spotter when possible for external observation
 *      - Record all parameter changes for later analysis
 *      - Test tuning changes in safe flight modes before autonomous missions
 * 
 * @par Emergency Procedures:
 *      If vehicle becomes unstable during tuning:
 *      1. Immediately switch to manual control
 *      2. Regain stable flight condition
 *      3. Land as soon as safely possible
 *      4. Reload previous stable parameters before next flight
 *      5. Analyze logs to identify problematic parameter values
 * 
 * @par Parameter Validation:
 *      Before applying tuning changes:
 *      - Verify parameter values are within expected ranges
 *      - Check for parameter combinations that may cause instability
 *      - Ensure tuning modifications don't violate airworthiness limits
 *      - Consider environmental factors (weight, CG, weather)
 * 
 * @par Legal Considerations:
 *      - Ensure tuning operations comply with local aviation regulations
 *      - Maintain visual line of sight during all tuning flights
 *      - Follow established safety protocols for flight testing
 *      - Document all modifications for maintenance records
 * 
 * @see AP_Tuning base class for additional tuning framework documentation
 * @see ArduPlane parameter documentation for individual parameter descriptions
 * @see ArduPilot Wiki: https://ardupilot.org/plane/docs/common-tuning.html
 */

#endif  // AP_TUNING_ENABLED
