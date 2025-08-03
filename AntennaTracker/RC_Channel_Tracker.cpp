/**
 * @file RC_Channel_Tracker.cpp
 * @brief RC Channel implementation for AntennaTracker vehicle type
 * 
 * @details This file implements the RC channel handling for the AntennaTracker vehicle,
 *          providing radio control input processing for manual antenna control operations.
 *          The AntennaTracker has simplified RC requirements compared to other vehicle types,
 *          focusing primarily on manual override of automatic tracking functions.
 * 
 * @note AntennaTracker does not use traditional flight modes, simplifying RC channel mapping
 * @warning RC input validation is critical for antenna tracking safety and collision avoidance
 */

#include "Tracker.h"

#include "RC_Channel_Tracker.h"

/**
 * @brief Macro definitions for RC channel parameter integration
 * 
 * @details These macros configure the RC channel parameter system to use the
 *          AntennaTracker-specific RC_Channels_Tracker and RC_Channel_Tracker classes.
 *          This enables proper parameter management and ensures tracker-specific
 *          RC channel behavior is correctly integrated with the common RC framework.
 * 
 * @note These macros must be defined before including RC_Channels_VarInfo.h
 * @see RC_Channels_VarInfo.h for common RC parameter definitions
 */
#define RC_CHANNELS_SUBCLASS RC_Channels_Tracker
#define RC_CHANNEL_SUBCLASS RC_Channel_Tracker

/**
 * @brief Include common RC channel parameter definitions
 * 
 * @details This header provides standardized parameter handling across all
 *          ArduPilot vehicle types. The RC_Channels_VarInfo.h file contains
 *          the AP_Param parameter table entries that are common to all vehicles,
 *          enabling consistent RC configuration and calibration procedures.
 * 
 *          For AntennaTracker, the RC system supports the following parameters:
 *          - RC1_MIN, RC1_MAX, RC1_TRIM: Yaw channel calibration values
 *          - RC2_MIN, RC2_MAX, RC2_TRIM: Pitch channel calibration values
 *          - RC1_REV, RC2_REV: Channel direction reversal flags
 *          - RC1_DZ, RC2_DZ: Dead zone settings for center stability
 * 
 * @note Parameter validation occurs during system initialization
 * @warning Incorrect RC calibration can result in erratic antenna movement
 * @see Parameters.h for tracker-specific RC parameter definitions
 */
#include <RC_Channel/RC_Channels_VarInfo.h>

/**
 * @brief RC Signal Processing and Safety Documentation
 * 
 * @details The AntennaTracker RC system implements several key safety and
 *          processing mechanisms that differ from other ArduPilot vehicles:
 * 
 *          RC Input Processing Pipeline:
 *          1. Hardware PWM capture via HAL UART/SPI interfaces
 *          2. Signal validation and range checking (typically 1000-2000µs)
 *          3. Dead zone application around trim values for stability
 *          4. Direction reversal application if RC*_REV parameters are set
 *          5. Scaling to servo output ranges with limit enforcement
 * 
 *          Safety Mechanisms:
 *          - No RC failsafe for antenna trackers (always returns false)
 *          - Manual control validation through MAVLink MANUAL_CONTROL messages
 *          - Servo range limiting to prevent mechanical damage
 *          - Startup delay enforcement before allowing servo movement
 *          - Safety switch integration for emergency stop capability
 * 
 *          Manual Control Override Procedures:
 *          - MANUAL mode: Direct RC-to-servo mapping with trim and limit enforcement
 *          - MAVLink override: tracking_manual_control() processes external commands
 *          - Emergency stop: Safety switch or STOP mode halts all movement
 *          - Servo testing: SERVOTEST mode allows direct PWM output for calibration
 * 
 * @warning RC inputs are not validated for signal quality - use MAVLink for critical control
 * @warning Antenna mechanical limits must be properly configured to prevent damage
 * @note RC failsafe is intentionally disabled - trackers rely on MAVLink telemetry loss detection
 * @see tracking.cpp for manual control message handling implementation
 * @see servos.cpp for servo output generation and limit enforcement
 * @see mode_manual.cpp for RC-to-servo mapping in MANUAL mode
 */

/**
 * @brief Retrieve the flight mode channel number for AntennaTracker
 * 
 * @details AntennaTracker does not utilize traditional flight mode switching
 *          via RC channels like other ArduPilot vehicles. Instead, mode changes
 *          are typically handled through MAVLink commands from ground control
 *          stations or autonomous tracking logic. This method returns a fixed
 *          value to maintain compatibility with the RC channel framework.
 * 
 *          Unlike planes, copters, and rovers that require dynamic flight mode
 *          switching for different operational phases, antenna trackers operate
 *          in a simplified mode structure focused on target tracking behaviors:
 *          - MANUAL: Direct RC control of pan/tilt servos
 *          - AUTO: Automatic tracking based on vehicle telemetry
 *          - SCAN: Automated scanning when target is lost
 *          - GUIDED: External command-driven positioning
 *          - STOP: Halt all antenna movement
 *          - SERVOTEST: Direct servo testing for calibration
 * 
 * @return int8_t Always returns 1, indicating no flight mode channel is used
 * 
 * @note This differs from other ArduPilot vehicles which use RC channels for mode selection
 * @note Flight mode changes for tracker should use set_mode() or MAVLink commands
 * @note RC input channels (CH_YAW, CH_PITCH) are used for manual antenna control, not mode switching
 * @warning Do not rely on RC channel input for critical mode transitions
 * @warning Manual RC control only functions when in MANUAL mode
 * @warning RC input validation occurs at the servo level, not in this class
 * 
 * @see Tracker::set_mode() for proper mode change procedures
 * @see Mode class implementations for available tracker modes
 * @see RC_Channels_Tracker::in_rc_failsafe() for RC failsafe behavior
 * @see tracking_manual_control() in tracking.cpp for MAVLink manual control handling
 */
int8_t RC_Channels_Tracker::flight_mode_channel_number() const
{
    // AntennaTracker does not use RC channels for flight mode selection
    // Mode changes are handled through ground control station commands
    // or automatic tracking logic based on vehicle position updates
    // 
    // RC channels CH_YAW (typically channel 1) and CH_PITCH (typically channel 2)
    // are used for direct servo control in MANUAL mode, but not for mode switching
    // 
    // This fixed return value maintains compatibility with the RC_Channels
    // framework while indicating that flight mode switching is not supported
    // via RC input for the antenna tracker vehicle type
    return 1;
}
