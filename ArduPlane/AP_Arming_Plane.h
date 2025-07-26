/**
 * @file AP_Arming_Plane.h
 * @brief ArduPlane-specific arming system interface and safety check implementation
 * 
 * @details This header defines the fixed-wing aircraft arming system that extends
 *          the base ArduPilot arming framework with plane-specific safety checks,
 *          quadplane validation, and mission verification. The system implements
 *          comprehensive pre-flight validation ensuring safe autonomous operation
 *          of fixed-wing and VTOL aircraft configurations.
 * 
 * The ArduPlane arming system validates:
 * - Fixed-wing specific sensor requirements (airspeed, compass alignment)
 * - Quadplane/VTOL configuration and motor setup
 * - Mission planning for fixed-wing flight characteristics
 * - RC control surface and motor output validation
 * - Terrain database requirements for autonomous missions
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPlane 3.0
 * 
 * Source: /ArduPlane/AP_Arming_Plane.h
 */

#pragma once

#include <AP_Arming/AP_Arming.h>

#ifndef AP_PLANE_BLACKBOX_LOGGING
#define AP_PLANE_BLACKBOX_LOGGING 0
#endif
/**
 * @brief ArduPlane-specific arming system implementing fixed-wing safety validation
 * 
 * @details The AP_Arming_Plane class extends the base AP_Arming framework to provide
 *          comprehensive safety checks tailored for fixed-wing aircraft operations.
 *          This includes traditional planes, quadplanes (VTOL), and hybrid configurations
 *          requiring specialized validation beyond standard multirotor systems.
 * 
 * Key Fixed-Wing Specific Features:
 * - Airspeed sensor validation for autonomous flight safety
 * - Control surface deflection and trim validation
 * - Quadplane motor configuration and transition capability checks
 * - Mission planning validation for fixed-wing flight characteristics
 * - Terrain database integration for autonomous terrain following
 * - RC control validation with proper failsafe configuration
 * 
 * Inheritance Architecture:
 * This class inherits from AP_Arming and overrides critical methods to implement
 * plane-specific logic while maintaining compatibility with the base arming framework.
 * The inheritance enables shared safety infrastructure across all ArduPilot vehicles
 * while allowing specialized validation for fixed-wing operational requirements.
 * 
 * Safety-Critical Implementation:
 * All arming checks are designed with safety-first principles, ensuring that the
 * aircraft cannot be armed unless all critical systems are verified operational.
 * Failed checks prevent arming and provide detailed error reporting through the
 * ground control station interface.
 * 
 * @note This class is instantiated once per plane vehicle and manages all
 *       pre-flight safety validation and arming state transitions
 * @warning All safety checks must pass before vehicle arming is permitted
 * 
 * Source: /ArduPlane/AP_Arming_Plane.cpp for implementation details
 */
class AP_Arming_Plane : public AP_Arming
{
public:
    /**
     * @brief Constructor for ArduPlane-specific arming system
     * 
     * @details Initializes the plane arming system by calling the base AP_Arming
     *          constructor and setting up parameter object defaults for the
     *          fixed-wing specific configuration parameters. This ensures proper
     *          parameter inheritance and default value initialization.
     * 
     * @note Called once during vehicle initialization
     * @warning Must complete before any arming operations can be performed
     */
    AP_Arming_Plane()
        : AP_Arming()
    {
        AP_Param::setup_object_defaults(this, var_info);
    }

    /**
     * @brief Copy constructor and assignment operator disabled for safety
     * 
     * @details Prevents accidental copying of the arming state which could lead
     *          to inconsistent safety validation states across multiple instances.
     *          The arming system must remain a singleton per vehicle.
     */
    CLASS_NO_COPY(AP_Arming_Plane);

    /**
     * @brief Perform comprehensive pre-arm safety checks for fixed-wing aircraft
     * 
     * @details Executes all required safety validation checks before allowing
     *          vehicle arming. Includes plane-specific checks for airspeed sensors,
     *          control surfaces, quadplane configuration, and mission validation.
     *          Extends base class checks with fixed-wing operational requirements.
     * 
     * @param[in] report If true, display detailed failure messages via GCS
     * 
     * @return true if all pre-arm checks pass, false if any check fails
     * 
     * @note Called every time arming is attempted before arm_checks()
     * @warning Vehicle cannot be armed if this function returns false
     */
    bool pre_arm_checks(bool report) override;

    /**
     * @brief Final arming validation checks with method-specific requirements
     * 
     * @details Performs final validation checks before transitioning to armed state.
     *          Validates the arming method (RC, GCS, or autonomous) and ensures
     *          all systems are ready for flight operations. Includes delay arming
     *          logic for quadplane configurations.
     * 
     * @param[in] method Arming method (RC_TX, MAVLINK, etc.)
     * 
     * @return true if arming is permitted, false if arming should be denied
     * 
     * @note Called after pre_arm_checks() pass during arming sequence
     * @warning Critical safety gate before motors become active
     */
    bool arm_checks(AP_Arming::Method method) override;

    /**
     * @brief Parameter information structure for ArduPlane arming configuration
     * 
     * @details Static parameter table defining all configurable parameters
     *          specific to the ArduPlane arming system. Includes blackbox logging
     *          settings and plane-specific arming behavior parameters.
     * 
     * @note Used by AP_Param system for parameter persistence and management
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Disarm the vehicle with safety validation and method verification
     * 
     * @details Safely transitions the vehicle from armed to disarmed state with
     *          appropriate safety checks and motor shutdown procedures. Handles
     *          different disarming methods (pilot, GCS, automatic) with proper
     *          validation and logging.
     * 
     * @param[in] method Disarming method (RC_TX, MAVLINK, timeout, etc.)
     * @param[in] do_disarm_checks If true, perform safety checks before disarming
     * 
     * @return true if disarming successful, false if disarming prevented
     * 
     * @note Overrides base class to handle plane-specific disarming logic
     * @warning Emergency situations may bypass normal disarm checks
     */
    bool disarm(AP_Arming::Method method, bool do_disarm_checks=true) override;

    /**
     * @brief Arm the vehicle after complete safety validation
     * 
     * @details Transitions vehicle from disarmed to armed state following successful
     *          completion of all safety checks. Handles method-specific arming logic,
     *          delay arming for quadplanes, and proper system state transitions.
     * 
     * @param[in] method Arming method requesting vehicle arm
     * @param[in] do_arming_checks If true, perform full arming validation
     * 
     * @return true if arming successful, false if arming denied
     * 
     * @note Final step in arming sequence after all checks pass
     * @warning Once armed, motors may spin and aircraft may become dangerous
     */
    bool arm(AP_Arming::Method method, bool do_arming_checks=true) override;

    /**
     * @brief Update soft-armed state for quadplane motor management
     * 
     * @details Manages the soft-armed state used by quadplane configurations
     *          to control motor startup timing and prevent immediate full power
     *          upon arming. Provides smooth transition for VTOL operations.
     * 
     * @note Called regularly during armed operations for quadplane vehicles
     * @warning Affects motor behavior in quadplane/VTOL configurations
     */
    void update_soft_armed();

    /**
     * @brief Get current delay arming state for quadplane configurations
     * 
     * @details Returns whether the arming system is currently in delay mode,
     *          typically used by quadplane vehicles to prevent immediate motor
     *          startup and allow for proper system initialization.
     * 
     * @return true if delay arming is active, false if normal arming
     * 
     * @note Used by motor controllers to determine startup behavior
     */
    bool get_delay_arming() const { return delay_arming; };

    /**
     * @brief Mandatory safety checks that cannot be bypassed by parameters
     * 
     * @details Performs critical safety validation that must always pass regardless
     *          of ARMING_CHECK parameter settings or forced arming attempts. These
     *          checks protect against catastrophic failures that could result in
     *          loss of aircraft or danger to personnel.
     * 
     * @param[in] display_failure If true, show detailed failure messages
     * 
     * @return true if all mandatory checks pass, false if critical failure detected
     * 
     * @note Only called when ARMING_CHECK is disabled or arming is forced
     * @warning Failure of these checks always prevents arming regardless of settings
     */
    bool mandatory_checks(bool display_failure) override;

protected:
    /**
     * @brief Validate inertial navigation system for fixed-wing operations
     * 
     * @details Performs plane-specific validation of the inertial navigation system
     *          including IMU health, compass calibration, and EKF state validation.
     *          Ensures navigation sensors meet requirements for autonomous fixed-wing
     *          flight including attitude estimation and position accuracy.
     * 
     * @param[in] report If true, display detailed failure information via GCS
     * 
     * @return true if INS systems are healthy and ready, false if validation fails
     * 
     * @note Overrides base class to add plane-specific INS requirements
     * @warning Navigation system failures can result in loss of aircraft control
     */
    bool ins_checks(bool report) override;

    /**
     * @brief Determine if terrain database is required for current mission
     * 
     * @details Analyzes mission parameters and flight mode configuration to determine
     *          whether terrain database support is mandatory for safe operation.
     *          Fixed-wing aircraft may require terrain data for automatic terrain
     *          following and obstacle avoidance during autonomous missions.
     * 
     * @return true if terrain database access is required, false if optional
     * 
     * @note Overrides base class with plane-specific terrain requirements
     * @warning Terrain following without database can result in ground collision
     */
    bool terrain_database_required() const override;

    /**
     * @brief Comprehensive quadplane/VTOL configuration validation
     * 
     * @details Validates all aspects of quadplane configuration including motor
     *          setup, tilt servo operation, transition parameters, and flight mode
     *          compatibility. Ensures VTOL systems are properly configured for
     *          safe vertical and forward flight operations.
     * 
     * @param[in] display_failure If true, show detailed error messages for failures
     * 
     * @return true if quadplane configuration is valid, false if setup errors detected
     * 
     * @note Only relevant for vehicles with quadplane/VTOL capabilities enabled
     * @warning Improper quadplane setup can result in loss of aircraft during transition
     */
    bool quadplane_checks(bool display_failure);

    /**
     * @brief Validate mission planning for fixed-wing flight characteristics
     * 
     * @details Analyzes uploaded mission for compatibility with fixed-wing aircraft
     *          limitations including minimum turn radius, climb/descent rates, and
     *          airfield requirements. Verifies mission waypoints are reachable and
     *          safe for autonomous execution.
     * 
     * @param[in] report If true, display detailed mission validation results
     * 
     * @return true if mission is valid for fixed-wing execution, false if mission errors
     * 
     * @note Overrides base class with plane-specific mission requirements
     * @warning Invalid missions can result in impossible navigation commands
     */
    bool mission_checks(bool report) override;

    /**
     * @brief Validate RC receiver functionality when configured for use
     * 
     * @details Checks that RC receiver is properly connected and receiving valid
     *          signals when RC control is enabled in the configuration. Validates
     *          control surface mapping, failsafe settings, and signal quality for
     *          safe manual control operations.
     * 
     * @param[in] display_failure If true, show RC system error details
     * 
     * @return true if RC system ready or not required, false if RC errors detected
     * 
     * @note Only performs checks when RC receiver is configured for use
     * @warning RC failures can prevent manual override during emergencies
     */
    bool rc_received_if_enabled_check(bool display_failure);

private:
    /**
     * @brief Internal state transition handler for arming/disarming events
     * 
     * @details Manages internal state transitions when the vehicle arms or disarms,
     *          handling proper sequencing of subsystem notifications, logging events,
     *          and system state updates. Ensures consistent state management across
     *          all vehicle systems during arming transitions.
     * 
     * @note Called internally during arm/disarm operations
     * @warning Must maintain consistent state to prevent system confusion
     */
    void change_arm_state(void);

    /**
     * @brief Delay arming flag for quadplane motor spool-up management
     * 
     * @details Boolean flag controlling delayed motor startup for quadplane vehicles
     *          to prevent immediate full power application upon arming. Provides
     *          smooth transition behavior and reduces stress on mechanical systems.
     *          
     *          Duration controlled by AP_ARMING_DELAY_MS parameter. Only active when
     *          OPTION_DELAY_ARMING or OPTION_TILT_DISARMED options are enabled.
     * 
     * @note Oneshot behavior - resets after arming sequence completes
     * @warning Affects motor behavior in quadplane/VTOL configurations only
     */
    bool delay_arming;

#if AP_PLANE_BLACKBOX_LOGGING
    /**
     * @brief Speed threshold parameter for blackbox logging activation
     * 
     * @details Configurable speed threshold (in m/s) above which blackbox logging
     *          is activated for flight data recording. Used for performance analysis
     *          and post-flight investigation of high-speed flight phases.
     * 
     * @note Only available when AP_PLANE_BLACKBOX_LOGGING is enabled
     * @warning High-rate logging can consume storage space rapidly
     */
    AP_Float blackbox_speed;

    /**
     * @brief Timestamp of last speed threshold exceedance for blackbox logging
     * 
     * @details Records the system time (in milliseconds) when the aircraft last
     *          exceeded the blackbox speed threshold. Used to manage logging state
     *          transitions and prevent excessive logging activation/deactivation.
     * 
     * @note Timestamp in milliseconds since system boot
     * @warning Used for internal state management only
     */
    uint32_t last_over_3dspeed_ms;
#endif
};
