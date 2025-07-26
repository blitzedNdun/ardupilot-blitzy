/**
 * @file mode_fbwb.cpp
 * @brief FLY BY WIRE B (FBWB) flight mode implementation for ArduPlane
 * 
 * @details This file implements the ModeFBWB class, providing stabilized flight control
 *          with automatic altitude and airspeed management. FBWB mode combines manual
 *          roll control with automatic altitude hold and airspeed control, offering
 *          an intermediate level of pilot assistance between manual and fully autonomous modes.
 * 
 * @note FBWB mode is particularly useful for pilots who want roll control while
 *       maintaining consistent altitude and airspeed performance without constant
 *       throttle and elevator adjustments.
 * 
 * @warning Ensure proper RC calibration and safety parameters are configured before
 *          using FBWB mode. Automatic trim adjustments require stable flight conditions.
 * 
 * Source: ArduPlane/mode_fbwb.cpp
 * Dependencies: ArduPlane/mode.h, ArduPlane/Plane.h
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Initialize and enter FLY BY WIRE B flight mode
 * 
 * @details This method performs critical initialization when entering FBWB mode:
 *          - Initializes soaring controller for thermal detection and exploitation
 *          - Sets current altitude as the target altitude for altitude hold
 *          - Prepares automatic altitude and airspeed control systems
 * 
 * @return true Always returns true indicating successful mode entry
 * 
 * @note The current altitude becomes the target altitude, providing immediate
 *       altitude hold capability without altitude changes during mode transition
 * 
 * @warning Entering FBWB mode at very low altitudes may not provide sufficient
 *          altitude margin for automatic altitude control. Ensure adequate altitude
 *          before mode entry.
 * 
 * Integration Points:
 * - Soaring controller: Automatically detects thermals and adjusts flight path
 * - Altitude controller: Locks current altitude as target for hold operation
 * - TECS (Total Energy Control System): Manages airspeed and altitude coordination
 */
bool ModeFBWB::_enter()
{
#if HAL_SOARING_ENABLED
    /**
     * Initialize ArduSoar soaring controller for autonomous thermal exploitation
     * 
     * @details When soaring is enabled, the controller automatically detects thermals
     *          and adjusts the flight path to exploit rising air masses for energy gain.
     *          This provides extended flight time and autonomous thermal flying capability.
     * 
     * Safety: Soaring controller operates within normal flight envelope limits
     */
    plane.g2.soaring_controller.init_cruising();
#endif

    /**
     * Set target altitude to current altitude for immediate altitude hold
     * 
     * @details This prevents unwanted altitude changes during mode transition by
     *          using the current altitude as the baseline for altitude control.
     *          The TECS system will maintain this altitude using elevator and throttle.
     * 
     * Safety: Ensures smooth mode transition without altitude deviation
     */
    plane.set_target_altitude_current();

    return true;
}

/**
 * @brief Execute FLY BY WIRE B flight mode control logic (called at main loop rate)
 * 
 * @details FBWB mode provides stabilized flight with the following control characteristics:
 *          - Manual roll control: Pilot roll stick directly controls desired roll angle
 *          - Automatic altitude hold: Maintains target altitude using elevator/throttle
 *          - Automatic airspeed control: TECS manages throttle for target airspeed
 *          - Load factor management: Prevents excessive G-forces during maneuvers
 *          - Speed/height coordination: Balances energy management for optimal performance
 * 
 * Control Authority Distribution:
 * - Roll: Direct pilot control with configurable limits (±45° typical)
 * - Pitch: Automatic altitude hold with load factor limiting
 * - Yaw: Automatic coordination and stability augmentation
 * - Throttle: Automatic airspeed control via TECS energy management
 * 
 * @note This method is called at the main control loop frequency (typically 400Hz)
 *       ensuring responsive control and smooth flight characteristics
 * 
 * @warning Roll control is limited by ROLL_LIMIT_DEG parameter to prevent
 *          dangerous attitudes. Load factor limiting prevents structural damage
 *          and pilot disorientation during aggressive maneuvers.
 * 
 * Safety Features:
 * - Roll angle limiting prevents dangerous bank angles
 * - Load factor management protects aircraft structure and pilot
 * - Automatic altitude hold prevents inadvertent terrain contact
 * - Airspeed control maintains safe flight speeds
 * 
 * Integration with Control Systems:
 * - TECS: Total Energy Control System manages altitude/airspeed tradeoffs
 * - Load factor calculation: Monitors G-forces for safety limiting
 * - Speed/height controller: Coordinates throttle and elevator for efficiency
 */
void ModeFBWB::update()
{
    /**
     * Calculate desired roll angle from pilot input with safety limiting
     * 
     * @details Converts normalized pilot roll input (-1.0 to +1.0) to commanded
     *          roll angle in centidegrees, applying configured roll limits for safety.
     *          The roll limit prevents excessive bank angles that could lead to
     *          stall, structural damage, or loss of control.
     * 
     * Formula: nav_roll_cd = pilot_input * roll_limit_cd
     * - pilot_input: -1.0 to +1.0 from RC transmitter
     * - roll_limit_cd: Maximum roll angle in centidegrees (e.g., 4500 = 45°)
     * 
     * Safety: Roll limiting prevents dangerous attitudes and maintains controllability
     * 
     * Thanks to Yury MonZon for the original altitude limit implementation!
     */
    plane.nav_roll_cd = plane.channel_roll->norm_input() * plane.roll_limit_cd;
    
    /**
     * Update aircraft load factor for structural and pilot safety
     * 
     * @details Calculates current G-forces experienced by the aircraft based on
     *          airspeed, roll angle, and flight path. Load factor monitoring prevents:
     *          - Structural damage from excessive G-forces
     *          - Pilot disorientation from high-G maneuvers  
     *          - Stall conditions from excessive loading
     * 
     * Load factor is used by:
     * - TECS for energy management calculations
     * - Stall prevention systems
     * - Flight envelope protection
     * 
     * Safety: Continuous monitoring enables protective actions before limits exceeded
     */
    plane.update_load_factor();
    
    /**
     * Execute coordinated speed and height control for optimal flight performance
     * 
     * @details This function implements the core FBWB control logic:
     * 
     * Altitude Control:
     * - Maintains target altitude set during mode entry
     * - Uses elevator deflection to control pitch attitude
     * - Coordinates with throttle for energy management
     * 
     * Airspeed Control:
     * - Maintains target airspeed through throttle adjustment
     * - Compensates for altitude changes and wind conditions
     * - Prevents airspeed excursions that could lead to stall or overspeed
     * 
     * Energy Management:
     * - TECS algorithm balances altitude and airspeed priorities
     * - Manages total energy (kinetic + potential) for optimal performance
     * - Coordinates elevator and throttle for smooth, efficient flight
     * 
     * Integration Points:
     * - TECS: Primary energy management and control coordination
     * - Airspeed sensor: Provides feedback for speed control loop
     * - Barometric altimeter: Altitude feedback for height control
     * - GPS: Ground speed and climb rate information
     * 
     * Safety Features:
     * - Airspeed limiting prevents stall and overspeed conditions
     * - Altitude deviation alerts for significant deviations
     * - Throttle limiting prevents engine damage
     * - Smooth control responses prevent pilot-induced oscillations
     */
    plane.update_fbwb_speed_height();
}

