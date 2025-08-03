/**
 * @file qautotune.h
 * @brief Quadplane Automatic Tuning System
 * 
 * @details This file provides the QAutoTune class implementation for automatic 
 *          tuning of quadplane VTOL aircraft control parameters. The system 
 *          extends the AC_AutoTune_Multi framework to handle the unique 
 *          requirements of hybrid fixed-wing/multirotor aircraft, including 
 *          transition-specific tuning and hover-mode optimization.
 * 
 * @note Quadplane autotuning requires careful consideration of both hover 
 *       and forward flight characteristics to ensure safe operation across 
 *       all flight modes.
 * 
 * @warning Autotuning should only be performed in open areas with sufficient 
 *          altitude and clear weather conditions. Pilot should maintain 
 *          ready override capability throughout the tuning process.
 */

#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#include "quadplane.h"

/**
 * @def QAUTOTUNE_ENABLED
 * @brief Compile-time configuration flag for quadplane autotuning functionality
 * 
 * @details Enables quadplane autotuning support when both quadplane functionality
 *          is available and the system is running in SITL (Software-In-The-Loop)
 *          simulation environment. This conditional compilation ensures autotuning
 *          code is only included when applicable hardware and testing capabilities
 *          are present.
 * 
 * @note Currently restricted to SITL environments for safety during development
 *       and testing phases before deployment on physical hardware.
 */
#ifndef QAUTOTUNE_ENABLED
#define QAUTOTUNE_ENABLED (HAL_QUADPLANE_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif

#if QAUTOTUNE_ENABLED

#include <AC_AutoTune/AC_AutoTune_Multi.h>

/**
 * @class QAutoTune
 * @brief Quadplane Automatic Tuning Controller
 * 
 * @details The QAutoTune class provides specialized automatic tuning capabilities
 *          for quadplane (VTOL) aircraft by extending the multi-rotor autotuning
 *          framework. This class handles the unique control requirements of hybrid
 *          aircraft that operate in both hover and forward flight modes, with
 *          specific attention to transition phases and mode-specific parameter
 *          optimization.
 * 
 *          The autotuning process focuses on optimizing:
 *          - Hover mode stability and responsiveness (roll, pitch, yaw PIDs)
 *          - Altitude control during vertical operations
 *          - Transition behavior between flight modes
 *          - Motor mixing for quadplane configurations
 * 
 * @note This class inherits from AC_AutoTune_Multi and overrides specific
 *       methods to account for quadplane flight characteristics and pilot
 *       interface requirements unique to VTOL operations.
 * 
 * @warning Autotuning modifies critical flight control parameters. Always
 *          ensure adequate altitude, clear airspace, and be prepared for
 *          manual takeover. Test thoroughly in simulation before hardware use.
 * 
 * @see AC_AutoTune_Multi for base autotuning functionality
 * @see QuadPlane for quadplane flight control implementation
 */
class QAutoTune : public AC_AutoTune_Multi
{
public:
    /**
     * @brief Grant QuadPlane class access to private QAutoTune members
     * 
     * @details Allows the QuadPlane class to directly access QAutoTune internal
     *          state and methods for seamless integration between quadplane
     *          flight control and autotuning operations. This friend relationship
     *          enables efficient parameter updates and state synchronization
     *          during tuning procedures.
     */
    friend class QuadPlane;

    /**
     * @brief Initialize the quadplane autotuning system
     * 
     * @details Performs comprehensive initialization of the quadplane autotuning
     *          subsystem, including validation of quadplane configuration,
     *          parameter range checking, and setup of tuning state machines.
     *          This method ensures all prerequisites are met before allowing
     *          autotuning to commence.
     * 
     *          Initialization includes:
     *          - Verification of quadplane hardware configuration
     *          - Validation of current flight mode compatibility
     *          - Parameter range and sanity checking
     *          - Setup of PID controller backup values
     *          - Initialization of safety monitoring systems
     * 
     * @return true if initialization successful and autotuning can proceed
     * @return false if initialization failed due to configuration issues
     * 
     * @note Must be called before any autotuning operations can begin.
     *       Failed initialization indicates unsafe conditions for autotuning.
     * 
     * @warning Initialization failure often indicates hardware issues or
     *          invalid configuration that must be resolved before flight.
     *          Check all quadplane parameters and sensor health.
     */
    bool init() override;

protected:
    /**
     * @brief Get pilot-commanded vertical velocity for altitude control tuning
     * 
     * @details Retrieves the pilot's desired climb rate in centimeters per second
     *          from RC transmitter inputs, applying appropriate scaling and
     *          deadband processing for smooth altitude control during autotuning.
     *          This method accounts for quadplane-specific throttle characteristics
     *          and hover flight dynamics.
     * 
     *          The climb rate calculation considers:
     *          - RC throttle stick position and calibration
     *          - Configured deadband zones around neutral position  
     *          - Maximum climb/descent rate limitations
     *          - Exponential scaling curves for smooth control response
     * 
     * @return Desired climb rate in centimeters per second
     *         - Positive values indicate desired climb
     *         - Negative values indicate desired descent
     *         - Zero indicates altitude hold
     * 
     * @note Called at main loop rate during altitude control tuning phases.
     *       Values are filtered to prevent abrupt changes that could
     *       destabilize the tuning process.
     * 
     * @warning Excessive climb rate commands during tuning can lead to
     *          altitude deviations. Pilot inputs are limited to safe ranges.
     */
    float get_pilot_desired_climb_rate_cms(void) const override;

    /**
     * @brief Get pilot-commanded angular rates for attitude control tuning
     * 
     * @details Extracts pilot's desired roll, pitch, and yaw rate commands from
     *          RC transmitter inputs and converts them to appropriate units for
     *          attitude control tuning. This method handles quadplane-specific
     *          control scaling and applies safety limits to prevent aggressive
     *          maneuvers during autotuning procedures.
     * 
     *          Rate command processing includes:
     *          - RC stick position reading and calibration
     *          - Conversion from RC values to angular rates in radians/second
     *          - Application of rate limits appropriate for autotuning
     *          - Filtering to prevent step changes and noise
     * 
     * @param[out] des_roll_rad  Desired roll rate in radians per second
     * @param[out] des_pitch_rad Desired pitch rate in radians per second  
     * @param[out] des_yaw_rate_rads Desired yaw rate in radians per second
     * 
     * @note Called at control loop rate (typically 400Hz) during attitude
     *       tuning phases. Rate commands are constrained to prevent
     *       dangerous maneuvers that could compromise vehicle safety.
     * 
     * @warning High rate commands during autotuning can cause instability.
     *          Pilot should use gentle inputs and be prepared to take
     *          manual control if oscillations develop.
     */
    void get_pilot_desired_rp_yrate_rad(float &des_roll_rad, float &des_pitch_rad, float &des_yaw_rate_rads) override;

    /**
     * @brief Initialize altitude control limits for quadplane autotuning
     * 
     * @details Configures altitude boundaries and rate limits specific to
     *          quadplane operations during autotuning procedures. This method
     *          sets conservative limits to ensure the aircraft remains within
     *          safe altitude envelopes while allowing sufficient range for
     *          effective parameter optimization.
     * 
     *          Altitude limit configuration includes:
     *          - Maximum and minimum altitude boundaries
     *          - Climb and descent rate limitations  
     *          - Altitude hold precision requirements
     *          - Emergency recovery altitude thresholds
     * 
     * @note Limits are derived from current flight conditions, vehicle
     *       configuration, and safety parameters. Conservative values
     *       are used to prioritize safety over tuning aggressiveness.
     * 
     * @warning Altitude limits prevent autotuning from causing dangerous
     *          altitude excursions. Violating these limits will trigger
     *          automatic abort and return to manual control.
     */
    void init_z_limits() override;

#if HAL_LOGGING_ENABLED
    /**
     * @brief Log PID controller parameters and performance data
     * 
     * @details Records comprehensive PID controller state information to the
     *          onboard logging system for post-flight analysis and tuning
     *          validation. This method captures both current parameter values
     *          and performance metrics essential for evaluating autotuning
     *          effectiveness and diagnosing control issues.
     * 
     *          Logged data includes:
     *          - Current PID gains (P, I, D terms) for all axes
     *          - Control loop performance metrics (error, output, saturation)
     *          - Tuning progress indicators and phase information
     *          - Safety monitoring status and limit violations
     *          - Quadplane-specific parameters (motor mixing, transition rates)
     * 
     * @note Logging occurs at configurable rates to balance data completeness
     *       with storage efficiency. High-rate logging during critical tuning
     *       phases provides detailed analysis capability.
     * 
     * @warning Excessive logging can impact real-time performance on
     *          resource-constrained flight controllers. Monitor CPU usage
     *          and adjust logging rates if control loop timing is affected.
     * 
     * @see AP_Logger for logging system implementation
     */
    void log_pids() override;
#endif // HAL_LOGGING_ENABLED
};

/**
 * @brief End of conditional compilation block for quadplane autotuning
 * 
 * @details Closes the QAUTOTUNE_ENABLED conditional compilation block.
 *          When quadplane autotuning is not enabled (typically on hardware
 *          platforms without adequate resources or in production builds
 *          where autotuning is not required), this entire implementation
 *          is excluded from compilation.
 * 
 * @see QAUTOTUNE_ENABLED for compilation conditions
 */
#endif // QAUTOTUNE_ENABLED
