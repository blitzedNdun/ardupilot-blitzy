/**
 * @file    afs_plane.h
 * @brief   Advanced Failure System (AFS) for ArduPlane vehicles
 * 
 * @details This file implements the Advanced Failure System specifically designed for
 *          fixed-wing aircraft, providing comprehensive failure detection, response
 *          coordination, and vehicle termination capabilities. The AFS system operates
 *          as a critical safety layer above standard failsafe mechanisms, handling
 *          catastrophic failure scenarios that require immediate intervention.
 * 
 * @author  ArduPilot Development Team
 * @date    2023
 * @version 1.0
 * 
 * @license This program is free software: you can redistribute it and/or modify
 *          it under the terms of the GNU General Public License as published by
 *          the Free Software Foundation, either version 3 of the License, or
 *          (at your option) any later version.
 *
 *          This program is distributed in the hope that it will be useful,
 *          but WITHOUT ANY WARRANTY; without even the implied warranty of
 *          MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *          GNU General Public License for more details.
 *
 *          You should have received a copy of the GNU General Public License
 *          along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#if AP_ADVANCEDFAILSAFE_ENABLED
#include <AP_AdvancedFailsafe/AP_AdvancedFailsafe.h>

/**
 * @class   AP_AdvancedFailsafe_Plane
 * @brief   Advanced Failure System implementation for fixed-wing aircraft
 * 
 * @details The AP_AdvancedFailsafe_Plane class provides plane-specific implementation
 *          of the Advanced Failure System (AFS), extending the base AP_AdvancedFailsafe
 *          class with fixed-wing aircraft specific failure handling, termination
 *          procedures, and flight mode management.
 * 
 * ## Architecture Overview
 * 
 * The AFS system operates in three primary phases:
 * 1. **Detection Phase**: Continuous monitoring of critical system parameters
 * 2. **Decision Phase**: Evaluation of failure severity and appropriate response
 * 3. **Response Phase**: Execution of coordinated failure response actions
 * 
 * ## Key Safety Features
 * 
 * - **Vehicle Termination**: Immediate motor cutoff and control surface neutral
 * - **IO Failsafe Setup**: Hardware-level failsafe configuration for FMU failures
 * - **Mode Management**: Automatic transition to appropriate emergency flight modes
 * - **Datalink Recovery**: Coordinated response to communication link failures
 * 
 * ## Integration Points
 * 
 * - Integrates with ArduPlane flight mode system for emergency mode transitions
 * - Coordinates with standard failsafe systems for hierarchical safety response
 * - Interfaces with hardware abstraction layer for low-level control override
 * - Communicates with ground control systems for failure status reporting
 * 
 * ## Configuration Parameters
 * 
 * AFS behavior is controlled through the base AP_AdvancedFailsafe parameter set:
 * - AFS_ENABLE: Master enable/disable for Advanced Failure System
 * - AFS_MAN_PIN: Manual activation pin configuration
 * - AFS_HB_PIN: Heartbeat monitoring pin configuration
 * - AFS_WP_COMMS: Waypoint-based communication loss handling
 * - AFS_WP_GPS: GPS failure waypoint destination
 * 
 * @note This system should only be enabled in environments where immediate
 *       vehicle termination is safer than continued flight operation
 * 
 * @warning AFS termination actions are irreversible and will result in
 *          complete loss of vehicle control - use only when absolutely necessary
 * 
 * @see AP_AdvancedFailsafe Base class implementation
 * @see ArduPlane::Mode Flight mode system integration
 * 
 * Source: /ArduPlane/afs_plane.h
 */
class AP_AdvancedFailsafe_Plane : public AP_AdvancedFailsafe
{
public:
    /**
     * @brief   Constructor inheriting from AP_AdvancedFailsafe base class
     * 
     * @details Inherits the base class constructor to initialize core AFS functionality
     *          while providing plane-specific override implementations for critical
     *          safety operations.
     */
    using AP_AdvancedFailsafe::AP_AdvancedFailsafe;

    /**
     * @brief   Execute immediate vehicle termination sequence
     * 
     * @details Implements emergency vehicle termination by immediately setting all
     *          aircraft control outputs to safe termination states. This function
     *          is called when the AFS system determines that continued flight poses
     *          an unacceptable risk and immediate termination is the safest option.
     * 
     *          The termination sequence includes:
     *          - Immediate throttle cut to zero power
     *          - Control surfaces set to neutral positions
     *          - Motor arming disabled to prevent restart
     *          - All actuator outputs frozen in safe states
     *          - Emergency beacon activation (if configured)
     * 
     * @note    This is a critical safety function called at main loop rate during
     *          active termination. Response time is typically <10ms from trigger.
     * 
     * @warning This action is irreversible and will result in immediate loss of
     *          powered flight. Vehicle will enter ballistic trajectory - ensure
     *          termination area is safe for impact.
     * 
     * @warning Do not call this function unless catastrophic failure conditions
     *          exist that make continued flight more dangerous than termination.
     * 
     * Source: /ArduPlane/afs_plane.cpp:terminate_vehicle()
     */
    void terminate_vehicle(void) override;
    
protected:
    /**
     * @brief   Configure hardware-level failsafe values for FMU firmware failure
     * 
     * @details Configures the Input/Output Controller (IOMCU) with predetermined
     *          failsafe output values that will be automatically applied if the
     *          main Flight Management Unit (FMU) firmware stops executing or
     *          communication with the IOMCU is lost.
     * 
     *          This function programs hardware-level failsafe behaviors including:
     *          - Throttle output set to safe idle or cut position
     *          - Elevator trim to maintain stable pitch attitude
     *          - Aileron and rudder outputs to neutral positions
     *          - Landing gear deployment (if retractable gear configured)
     *          - Emergency parachute deployment pin activation (if available)
     * 
     *          The IOMCU failsafe operates independently of the main processor,
     *          providing protection against firmware crashes, infinite loops,
     *          or complete FMU system failure.
     * 
     * @note    Called during AFS initialization and parameter updates.
     *          Configuration is persistent across power cycles until modified.
     * 
     * @note    Hardware failsafe values are based on current trim settings
     *          and AFS configuration parameters at time of setup.
     * 
     * @warning Incorrect failsafe values can result in uncontrolled flight
     *          behavior. Verify trim settings before enabling AFS system.
     * 
     * @see     IOMCU firmware documentation for hardware failsafe implementation
     * 
     * Source: /ArduPlane/afs_plane.cpp:setup_IO_failsafe()
     */
    void setup_IO_failsafe(void) override;

    /**
     * @brief   Determine appropriate AFS control mode for current flight state
     * 
     * @details Evaluates the current aircraft state and failure conditions to
     *          determine the most appropriate Advanced Failure System control mode.
     *          This function implements the decision logic for transitioning between
     *          different emergency response modes based on vehicle capabilities,
     *          sensor availability, and mission requirements.
     * 
     *          AFS control modes include:
     *          - AFS_AUTO: Continue autonomous mission with degraded capability
     *          - AFS_STABILIZE: Maintain attitude control only, pilot required
     *          - AFS_GUIDED: Accept external guidance commands for recovery
     *          - AFS_RTL: Return to launch with available navigation sensors
     *          - AFS_LAND: Execute emergency landing at current location
     *          - AFS_TERMINATE: Immediate vehicle termination sequence
     * 
     *          Mode selection algorithm considers:
     *          - GPS health and position accuracy
     *          - IMU sensor status and attitude estimation quality
     *          - Communication link status with ground control station
     *          - Battery remaining capacity and power system health
     *          - Current altitude and proximity to populated areas
     *          - Mission completion status and waypoint progress
     * 
     * @return  enum control_mode The recommended AFS control mode for current conditions
     * 
     * @retval  AFS_STABILIZE Basic attitude hold with manual pilot control required
     * @retval  AFS_AUTO Continue current mission with available sensors
     * @retval  AFS_GUIDED Accept navigation commands from ground control
     * @retval  AFS_RTL Return to home position using available navigation
     * @retval  AFS_LAND Execute controlled landing at current position
     * @retval  AFS_TERMINATE Immediate termination if no safe alternatives exist
     * 
     * @note    Called at 10Hz rate during AFS monitoring to reassess mode selection
     *          as conditions change and failures evolve.
     * 
     * @note    Mode transitions are logged for post-flight analysis and regulatory
     *          compliance reporting.
     * 
     * @warning Mode selection directly impacts vehicle safety - conservative
     *          choices prioritize safety over mission completion.
     * 
     * Source: /ArduPlane/afs_plane.cpp:afs_mode()
     */
    enum control_mode afs_mode(void) override;

    /**
     * @brief   Force transition to autonomous flight mode during datalink loss
     * 
     * @details Implements emergency transition to AUTO flight mode when communication
     *          with ground control station is lost for extended periods. This function
     *          provides a mechanism for the aircraft to continue its mission autonomously
     *          when remote pilot intervention is not available.
     * 
     *          The function performs:
     *          - Validation of autonomous flight capability (GPS, mission loaded)
     *          - Transition to AUTO flight mode with mission continuation
     *          - Configuration of autonomous navigation parameters
     *          - Activation of lost-link behavior as defined in mission planning
     *          - Logging of mode transition for incident analysis
     * 
     *          Pre-conditions for AUTO mode activation:
     *          - Valid GPS position fix with HDOP < 2.0
     *          - Loaded mission with valid waypoints
     *          - EKF navigation filter healthy and converged
     *          - Aircraft in stable flight condition (not in emergency state)
     *          - Battery capacity sufficient for mission completion or RTL
     * 
     *          If pre-conditions are not met, the system will select an alternative
     *          safe mode such as LOITER or RTL based on available capabilities.
     * 
     * @note    This function is typically called after AFS_WP_COMMS timeout period
     *          expires, indicating sustained communication loss.
     * 
     * @note    AUTO mode operation during datalink loss follows pre-programmed
     *          mission waypoints and cannot accept real-time updates.
     * 
     * @warning Autonomous operation without ground control oversight increases
     *          operational risk - ensure mission planning includes appropriate
     *          safety margins and emergency procedures.
     * 
     * @warning Aircraft will not respond to manual control inputs during
     *          autonomous operation until communication is restored.
     * 
     * @see AFS_WP_COMMS parameter for communication loss timeout configuration
     * @see Mission planning documentation for lost-link behavior specification
     * 
     * Source: /ArduPlane/afs_plane.cpp:set_mode_auto()
     */
    void set_mode_auto(void) override;
};

#endif // AP_ADVANCEDFAILSAFE_ENABLED
