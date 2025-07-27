#pragma once

#include <AP_Param/AP_Param.h>

/**
 * @brief Common parameter group for multicopter vehicle configuration
 * 
 * @details The AP_MultiCopter struct defines shared parameters used across all
 *          multicopter vehicle types in ArduPilot, including traditional multirotors,
 *          helicopters, and other rotorcraft configurations. These parameters are
 *          essential for safe attitude control and flight stabilization.
 *          
 *          This structure integrates with the AP_Param persistent storage system
 *          to provide runtime parameter configuration and tuning capabilities
 *          through ground control stations.
 * 
 * @note This parameter group is referenced by the AC_AttitudeControl library
 *       and various flight mode implementations for attitude limiting and
 *       safety enforcement.
 * 
 * @see AC_AttitudeControl for attitude control integration
 * @see libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.h for multicopter attitude control
 * @see ArduCopter flight modes for usage in stabilization and autonomous operations
 */
struct AP_MultiCopter {
    /**
     * @brief Maximum attitude angle limit for multicopter operations
     * 
     * @details Defines the maximum allowable roll and pitch angles (in centidegrees)
     *          that the multicopter can achieve during flight operations. This critical
     *          safety parameter prevents the vehicle from entering dangerous attitudes
     *          that could lead to loss of control or crashes.
     *          
     *          The angle_max parameter is enforced by the attitude control system
     *          across all flight modes, providing consistent safety margins for:
     *          - Manual flight modes (Stabilize, AltHold, Loiter)
     *          - Autonomous flight modes (Auto, Guided, RTL)
     *          - Emergency recovery procedures and failsafe actions
     *          
     *          During attitude control, the AC_AttitudeControl library uses this
     *          value to limit pilot inputs and autonomous navigation commands,
     *          ensuring the vehicle maintains controllable flight attitudes.
     * 
     * @param angle_max Maximum roll/pitch angle in centidegrees (0.01 degrees)
     *                  Valid range: 1000-8000 centidegrees (10°-80°)
     *                  Default: 4500 centidegrees (45°)
     *                  Units: centidegrees (1° = 100 centidegrees)
     * 
     * @warning CRITICAL SAFETY PARAMETER: Setting angle_max too high (>6000 cd / 60°)
     *          can lead to loss of altitude control and potential crashes due to
     *          insufficient vertical thrust component. Setting too low (<1000 cd / 10°)
     *          severely limits maneuverability and may prevent effective navigation.
     * 
     * @warning Modifications to this parameter should only be made by experienced
     *          pilots with thorough understanding of multicopter flight dynamics.
     *          Always test changes in a safe environment before operational flights.
     * 
     * Usage Examples:
     * @code
     * // Conservative angle limit for stable aerial photography
     * angle_max = 2500;  // 25 degrees - smooth, stable flight
     * 
     * // Standard configuration for general purpose flying
     * angle_max = 4500;  // 45 degrees - good balance of agility and stability
     * 
     * // Aggressive configuration for racing/aerobatics (ADVANCED USERS ONLY)
     * angle_max = 6000;  // 60 degrees - high agility, requires expert piloting
     * @endcode
     * 
     * Integration with Flight Systems:
     * - AC_AttitudeControl: Enforces angle limits in all attitude control modes
     * - Flight Modes: Applied consistently across Stabilize, AltHold, Loiter, Auto, etc.
     * - Failsafe Systems: Ensures recovery maneuvers respect attitude limits
     * - Position Control: Limits lean angles during waypoint navigation
     * 
     * @note The angle_max parameter affects both roll and pitch axes equally.
     *       Yaw is not constrained by this parameter as it does not affect
     *       the vehicle's ability to maintain altitude.
     * 
     * @note When attitude errors exceed this limit, the control system will
     *       saturate the demanded attitude to angle_max while maintaining
     *       the relative control authority distribution.
     * 
     * @note This parameter is stored persistently in EEPROM/Flash memory through
     *       the AP_Param system, allowing configuration changes to survive
     *       power cycles and firmware updates.
     * 
     * @see libraries/AC_AttitudeControl/AC_AttitudeControl.cpp for implementation details
     * @see libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.cpp for multicopter-specific usage
     * @see ArduCopter flight mode implementations for practical applications
     */
    AP_Int16 angle_max;
};
