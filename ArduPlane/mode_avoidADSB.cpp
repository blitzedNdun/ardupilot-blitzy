/**
 * @file mode_avoidADSB.cpp
 * @brief ADS-B Collision Avoidance Flight Mode Implementation
 * 
 * @details This file implements the AVOID_ADSB flight mode for ArduPlane, which provides
 *          automatic collision avoidance capabilities by integrating with ADS-B (Automatic
 *          Dependent Surveillance-Broadcast) traffic monitoring systems. This safety-critical
 *          flight mode is automatically activated when potential aircraft conflicts are 
 *          detected and performs evasive maneuvers to maintain safe separation.
 * 
 * @note This mode requires HAL_ADSB_ENABLED to be defined and active ADS-B hardware
 *       for proper collision detection and avoidance functionality.
 * 
 * @warning This is safety-critical code. All modifications must be thoroughly tested
 *          to ensure reliable collision avoidance behavior under all flight conditions.
 * 
 * Source: /ArduPlane/mode_avoidADSB.cpp
 */

#include "mode.h"
#include "Plane.h"

#if HAL_ADSB_ENABLED

/**
 * @brief Enter ADS-B avoidance flight mode
 * 
 * @details Initializes the ADS-B collision avoidance mode by delegating control to the
 *          guided flight mode subsystem. This mode is typically entered automatically
 *          when the AP_Avoidance_Plane system detects a potential aircraft collision
 *          through ADS-B traffic monitoring and determines evasive action is required.
 * 
 * @note This mode leverages the guided mode infrastructure to execute precise
 *       navigation commands for collision avoidance maneuvers while maintaining
 *       full autopilot control authority.
 * 
 * @warning Mode entry can occur during any flight phase. The guided mode delegation
 *          ensures smooth transition from the current flight mode without abrupt
 *          control discontinuities that could compromise vehicle stability.
 * 
 * @return true if mode entry successful, false if guided mode initialization fails
 * 
 * @see ModeGuided::enter() for detailed guided mode initialization sequence
 * @see AP_Avoidance_Plane::handle_avoidance() for collision detection logic
 * 
 * Source: /ArduPlane/mode_avoidADSB.cpp:_enter()
 */
bool ModeAvoidADSB::_enter()
{
    return plane.mode_guided.enter();
}

/**
 * @brief Execute main control loop for ADS-B avoidance flight mode
 * 
 * @details Performs continuous vehicle control updates during active collision avoidance
 *          operations by delegating to the guided mode control system. This method is
 *          called at the main control loop frequency (typically 50-400Hz) to maintain
 *          precise aircraft control during evasive maneuvers.
 * 
 * @note The guided mode update handles all aspects of vehicle control including:
 *       - Attitude and throttle control for stability
 *       - Navigation waypoint following for avoidance paths
 *       - Airspeed and altitude management during maneuvers
 *       - Integration with flight control surfaces and propulsion
 * 
 * @warning This method executes safety-critical collision avoidance maneuvers.
 *          The guided mode system must maintain aircraft control authority to
 *          ensure successful conflict resolution and return to safe flight conditions.
 * 
 * @note Avoidance maneuvers are computed by AP_Avoidance_Plane and executed through
 *       guided mode waypoint navigation, providing smooth and predictable flight paths
 *       while maintaining safe separation from detected traffic conflicts.
 * 
 * @see ModeGuided::update() for detailed control loop implementation
 * @see AP_Avoidance_Plane::handle_avoidance_horizontal() for horizontal maneuver logic
 * @see AP_Avoidance_Plane::handle_avoidance_vertical() for vertical maneuver logic
 * 
 * Source: /ArduPlane/mode_avoidADSB.cpp:update()
 */
void ModeAvoidADSB::update()
{
    plane.mode_guided.update();
}

/**
 * @brief Execute navigation logic for collision avoidance maneuvers
 * 
 * @details Implements the navigation behavior when the avoidance system determines
 *          that loitering is the appropriate evasive action. This typically occurs
 *          when horizontal or vertical separation maneuvers are insufficient and
 *          the aircraft needs to hold position while the traffic conflict resolves.
 * 
 * @note The zero parameter to update_loiter() instructs the system to use the
 *       WP_LOITER_RAD parameter value for loiter radius, ensuring consistent
 *       loitering behavior with other flight modes and pilot expectations.
 * 
 * @warning Loitering during collision avoidance must maintain safe separation from
 *          detected traffic. The loiter radius and altitude are critical safety
 *          parameters that affect conflict resolution effectiveness.
 * 
 * @details Navigation Decision Logic:
 *          - Called when avoidance system determines loitering is optimal strategy
 *          - Maintains current position while monitoring traffic situation
 *          - Uses standard loiter radius for predictable flight pattern
 *          - Continues until AP_Avoidance determines conflict is resolved
 * 
 * @note This method is called by the mode's navigation update cycle when the
 *       avoidance system has not provided specific waypoint guidance, indicating
 *       that position holding is the safest course of action.
 * 
 * @param None - Uses WP_LOITER_RAD parameter for loiter radius configuration
 * 
 * @see plane.update_loiter() for detailed loiter pattern implementation
 * @see AP_Avoidance_Plane::handle_recovery() for conflict resolution monitoring
 * @see WP_LOITER_RAD parameter documentation for radius configuration
 * 
 * Source: /ArduPlane/mode_avoidADSB.cpp:navigate()
 */
void ModeAvoidADSB::navigate()
{
    // Zero indicates to use WP_LOITER_RAD parameter for consistent loiter behavior
    // This provides predictable collision avoidance patterns when position holding
    // is determined to be the optimal strategy for traffic conflict resolution
    plane.update_loiter(0);
}

/**
 * @section ADS-B Integration Overview
 * 
 * @subsection System Architecture
 * The AVOID_ADSB flight mode operates as part of a comprehensive collision avoidance
 * system that integrates multiple ArduPlane subsystems:
 * 
 * - **ADS-B Hardware Interface**: Receives traffic data from transponder-equipped aircraft
 * - **AP_Avoidance_Plane**: Analyzes traffic conflicts and computes evasive maneuvers  
 * - **Guided Mode System**: Executes precise navigation commands for avoidance paths
 * - **Flight Mode Manager**: Coordinates mode transitions and recovery procedures
 * 
 * @subsection Traffic Conflict Resolution
 * The collision avoidance system implements a multi-layered approach to traffic conflicts:
 * 
 * 1. **Detection Phase**: ADS-B transponder data is continuously monitored for proximity threats
 * 2. **Analysis Phase**: Conflict geometry, closure rates, and time-to-collision are computed
 * 3. **Decision Phase**: Optimal avoidance strategy is selected (horizontal, vertical, or loiter)
 * 4. **Execution Phase**: AVOID_ADSB mode is activated and evasive maneuvers are performed
 * 5. **Recovery Phase**: Safe separation is confirmed and previous flight mode is restored
 * 
 * @subsection Safety-Critical Design Principles
 * 
 * @warning The collision avoidance system is designed with the following safety requirements:
 * 
 * - **Conservative Separation**: Maintains generous safety margins beyond minimum separation requirements
 * - **Predictable Maneuvers**: Uses smooth, predictable flight paths to avoid startling other pilots
 * - **Mode Transparency**: Integrates seamlessly with existing flight modes without pilot confusion
 * - **Graceful Degradation**: Continues operating safely even with partial ADS-B data availability
 * - **Pilot Override**: Allows manual pilot intervention at any time during avoidance maneuvers
 * 
 * @subsection Integration Dependencies
 * This mode requires proper configuration of the following systems:
 * 
 * - **ADSB_* Parameters**: ADS-B receiver configuration and threat detection thresholds
 * - **AVOID_* Parameters**: Avoidance behavior settings and safety margins  
 * - **WP_LOITER_RAD**: Loiter radius for position-holding avoidance strategies
 * - **Guided Mode Setup**: Proper guided mode configuration for navigation control
 * 
 * @note For complete system documentation, refer to:
 *       - AP_ADSB library documentation for transponder integration
 *       - AP_Avoidance documentation for threat analysis algorithms
 *       - ModeGuided documentation for navigation control implementation
 * 
 * @author ArduPilot Development Team
 * @version Compatible with ArduPlane 4.3+
 * @since First introduced in ArduPlane 3.5.0
 * 
 * Source: /ArduPlane/mode_avoidADSB.cpp
 */

#endif // HAL_ADSB_ENABLED

