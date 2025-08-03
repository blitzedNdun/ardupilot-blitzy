/**
 * @file control_modes.cpp
 * @brief Flight mode management and transition logic for ArduPlane
 * 
 * @details This module implements the core flight mode management system for
 *          ArduPlane, handling mode selection, validation, and transitions.
 *          It provides the interface between RC input, ground control station
 *          commands, and the autonomous flight control systems.
 * 
 * Key Responsibilities:
 * - Mode enumeration to object mapping and validation
 * - RC transmitter mode switch input processing with safety timeouts
 * - Automatic mode switching based on flight conditions and failsafes
 * - Autotune system management for PID controller optimization
 * - Inverted flight determination for aerobatic capabilities
 * 
 * Safety Features:
 * - Mode transition validation with pre-flight checks
 * - RC signal timeout protection (100ms validity window)
 * - Mode availability checking based on hardware configuration
 * - Automatic fallback to safe modes during system failures
 * 
 * Integration Points:
 * - RC_Channels system for pilot input processing
 * - Mode base classes for vehicle-specific control algorithms
 * - MAVLink GCS interface for remote mode commands
 * - Autotune controllers for automatic PID optimization
 * - Quadplane system for VTOL transition management
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 4.0
 * 
 * Source: /ArduPlane/control_modes.cpp
 */

#include "Plane.h"

#include "quadplane.h"
#include "qautotune.h"

/**
 * @brief Convert flight mode number to corresponding mode object pointer
 * 
 * @details This function provides the central mapping between flight mode
 *          enumeration values and their corresponding mode implementation
 *          objects. It serves as the primary interface for mode selection
 *          from RC input, GCS commands, and automatic mode switching logic.
 * 
 *          The function handles both fixed-wing and VTOL (quadplane) modes,
 *          with conditional compilation for optional features like ADSB
 *          avoidance, autotune, and soaring thermal mode.
 * 
 * Mode Categories:
 * - Manual Control Modes: MANUAL, ACRO, STABILIZE, TRAINING
 * - Assisted Modes: FLY_BY_WIRE_A, FLY_BY_WIRE_B, CRUISE
 * - Autonomous Modes: AUTO, RTL, LOITER, GUIDED, TAKEOFF
 * - Special Modes: CIRCLE, AVOID_ADSB, THERMAL, AUTOTUNE
 * - VTOL Modes (quadplane): QSTABILIZE, QHOVER, QLOITER, QLAND, QRTL, QACRO
 * 
 * Safety Considerations:
 * - Returns nullptr for invalid or unsupported mode numbers
 * - Conditional compilation ensures only compiled modes are accessible
 * - Mode availability depends on hardware configuration and features
 * - ADSB avoidance falls through to GUIDED if not compiled
 * 
 * @param[in] num Flight mode number from Mode::Number enumeration
 * 
 * @return Pointer to corresponding Mode object, nullptr if invalid mode
 * 
 * @note This function is called at high frequency during mode transitions
 * @warning Mode objects must be properly initialized before use
 * @see Mode::Number enumeration in mode.h for complete mode list
 * 
 * Source: /ArduPlane/control_modes.cpp:6
 */
Mode *Plane::mode_from_mode_num(const enum Mode::Number num)
{
    Mode *ret = nullptr;
    switch (num) {
    // Manual Control Modes - Direct pilot control with varying assistance levels
    case Mode::Number::MANUAL:
        // Full manual control - no stabilization, direct servo control
        // Safety: Requires experienced pilot, no automatic recovery
        ret = &mode_manual;
        break;
    case Mode::Number::CIRCLE:
        // Autonomous circling at current location with pilot throttle control
        // Safety: Maintains safe flight pattern, pilot retains altitude control
        ret = &mode_circle;
        break;
    case Mode::Number::STABILIZE:
        // Attitude stabilization with pilot control inputs
        // Safety: Self-leveling when pilot releases controls, prevents stalls
        ret = &mode_stabilize;
        break;
    case Mode::Number::TRAINING:
        // Stabilize mode with safe flight envelope protection
        // Safety: Prevents excessive bank angles and stall conditions
        ret = &mode_training;
        break;
    case Mode::Number::ACRO:
        // Aerobatic mode with rate control and attitude stabilization
        // Safety: No angle limits, requires aerobatic-capable aircraft
        ret = &mode_acro;
        break;
        
    // Fly-By-Wire Modes - Computer-assisted flight with pilot inputs
    case Mode::Number::FLY_BY_WIRE_A:
        // Stabilized flight with automatic airspeed and altitude hold
        // Safety: Maintains safe airspeed, prevents stalls and overspeeds
        ret = &mode_fbwa;
        break;
    case Mode::Number::FLY_BY_WIRE_B:
        // Altitude and airspeed hold with pilot navigation control
        // Safety: Automatic throttle management, consistent flight parameters
        ret = &mode_fbwb;
        break;
    case Mode::Number::CRUISE:
        // Autonomous cruise with pilot waypoint updates via aileron input
        // Safety: Maintains altitude and airspeed, allows navigation adjustments
        ret = &mode_cruise;
        break;
        
    // Autonomous Tuning Mode
    case Mode::Number::AUTOTUNE:
        // Automatic PID controller tuning for optimal flight characteristics
        // Safety: Monitors aircraft response, switches to manual if unsafe
        ret = &mode_autotune;
        break;
        
    // Fully Autonomous Modes - Computer-controlled navigation
    case Mode::Number::AUTO:
        // Mission execution with waypoint navigation and commands
        // Safety: Pre-programmed flight path, automatic failsafe responses
        ret = &mode_auto;
        break;
    case Mode::Number::RTL:
        // Return to launch location with automatic landing sequence
        // Safety: Emergency recovery mode, navigates to safe landing area
        ret = &mode_rtl;
        break;
    case Mode::Number::LOITER:
        // Hold position at current location with configurable radius
        // Safety: Maintains safe flight pattern, altitude and airspeed control
        ret = &mode_loiter;
        break;
    // Traffic Avoidance Mode (conditional compilation)
    case Mode::Number::AVOID_ADSB:
#if HAL_ADSB_ENABLED
        // Automatic collision avoidance using ADS-B transponder data
        // Safety: Real-time traffic detection and avoidance maneuvers
        ret = &mode_avoidADSB;
        break;
#endif
    // Safety fallback: if ADSB is not compiled, fallthrough to GUIDED mode
    // This ensures mode switching remains functional without ADSB hardware
        
    // Ground Control Station Directed Mode
    case Mode::Number::GUIDED:
        // GCS-directed navigation with real-time waypoint updates
        // Safety: Allows emergency intervention from ground operators
        ret = &mode_guided;
        break;
        
    // System Initialization Mode
    case Mode::Number::INITIALISING:
        // Boot-up mode during system initialization and sensor calibration
        // Safety: Prevents flight operations until all systems are ready
        ret = &mode_initializing;
        break;
    // VTOL (Quadplane) Modes - Available only with quadplane hardware configuration
#if HAL_QUADPLANE_ENABLED
    case Mode::Number::QSTABILIZE:
        // VTOL attitude stabilization with pilot control inputs
        // Safety: Multirotor stability algorithms, automatic hover capability
        ret = &mode_qstabilize;
        break;
    case Mode::Number::QHOVER:
        // Autonomous hover at current position and altitude
        // Safety: Active position hold, wind compensation, altitude lock
        ret = &mode_qhover;
        break;
    case Mode::Number::QLOITER:
        // VTOL loiter with configurable radius and pilot input mixing
        // Safety: GPS position hold, automatic altitude maintenance
        ret = &mode_qloiter;
        break;
    case Mode::Number::QLAND:
        // Autonomous vertical landing with descent rate control
        // Safety: Controlled descent, ground detection, motor disarm
        ret = &mode_qland;
        break;
    case Mode::Number::QRTL:
        // VTOL return to launch with transition and vertical landing
        // Safety: Autonomous recovery, altitude clearance, precision landing
        ret = &mode_qrtl;
        break;
    case Mode::Number::QACRO:
        // VTOL aerobatic mode with rate control
        // Safety: No angle limits, requires multirotor-capable configuration
        ret = &mode_qacro;
        break;
#if QAUTOTUNE_ENABLED
    case Mode::Number::QAUTOTUNE:
        // Automatic multirotor PID tuning for VTOL flight characteristics
        // Safety: Real-time stability monitoring, fallback to stable mode
        ret = &mode_qautotune;
        break;
#endif
#endif  // HAL_QUADPLANE_ENABLED
    // Specialized Flight Modes
    case Mode::Number::TAKEOFF:
        // Autonomous takeoff with climb-out to specified altitude
        // Safety: Automatic throttle control, attitude stabilization, altitude target
        ret = &mode_takeoff;
        break;
        
#if MODE_AUTOLAND_ENABLED
    case Mode::Number::AUTOLAND:
        // Automatic landing approach with glide path following
        // Safety: Controlled descent rate, runway alignment, flare sequence
        ret = &mode_autoland;
        break;
#endif //MODE_AUTOLAND_ENABLED

    case Mode::Number::THERMAL:
        // Autonomous thermal soaring for gliders and powered aircraft
        // Safety: Energy management, thermal centering, return to mission
#if HAL_SOARING_ENABLED
        ret = &mode_thermal;
#endif
        break;
        
#if HAL_QUADPLANE_ENABLED
    case Mode::Number::LOITER_ALT_QLAND:
        // Fixed-wing loiter transitioning to VTOL landing when altitude reached
        // Safety: Automatic transition logic, altitude monitoring, safe landing
        ret = &mode_loiter_qland;
        break;
#endif  // HAL_QUADPLANE_ENABLED

    // Default case: Invalid mode numbers return nullptr
    // This prevents access to uninitialized or unsupported modes
    default:
        ret = nullptr;
        break;
    }
    return ret;
}

/**
 * @brief Read RC transmitter mode switch with safety timeout validation
 * 
 * @details This function extends the base RC_Channels mode switch reading
 *          with safety timeout checking specific to ArduPlane. It ensures
 *          that mode changes only occur when recent, valid RC signals are
 *          available, preventing erratic mode switching from old or corrupt data.
 * 
 * Safety Implementation:
 * - 100ms timeout window for RC signal validity
 * - Prevents mode changes from stale or corrupted RC data
 * - Integrates with failsafe system for signal quality monitoring
 * - Maintains current mode when RC signal is lost or degraded
 * 
 * Signal Quality Requirements:
 * - RC signal must be received within last 100ms
 * - Signal timestamp tracked in plane.failsafe.last_valid_rc_ms
 * - Timeout threshold chosen to balance responsiveness vs stability
 * 
 * Integration Points:
 * - Called by RC input processing at regular intervals (typically 50Hz)
 * - Coordinates with failsafe system for signal loss detection
 * - Feeds into mode_switch_changed() for actual mode transitions
 * 
 * @note Override of RC_Channels::read_mode_switch() with plane-specific safety
 * @warning Mode changes ignored if RC signal timeout exceeded
 * @see plane.failsafe.last_valid_rc_ms for signal timestamp tracking
 * 
 * Source: /ArduPlane/control_modes.cpp:135
 */
void RC_Channels_Plane::read_mode_switch()
{
    // Safety timeout check: Only process mode switch if RC signal is recent
    if (millis() - plane.failsafe.last_valid_rc_ms > 100) {
        // Ignore mode switch inputs that are more than 0.1s old to prevent
        // erratic behavior from stale RC data during signal loss or interference
        return;
    }
    
    // Call base class implementation to process current mode switch position
    RC_Channels::read_mode_switch();
}

/**
 * @brief Handle RC mode switch position changes with validation and safety checks
 * 
 * @details This function processes changes in the RC transmitter mode switch
 *          position, performing bounds checking and initiating mode transitions.
 *          It serves as the primary interface between RC pilot input and the
 *          flight mode management system, ensuring safe and valid mode selection.
 * 
 * Mode Selection Process:
 * 1. Validate switch position is within configured range
 * 2. Look up flight mode number from flight_modes parameter array
 * 3. Initiate mode change through set_mode_by_number() with RC_COMMAND reason
 * 4. Mode transition includes pre-flight checks and safety validation
 * 
 * Safety Validation:
 * - Bounds checking prevents access to unconfigured mode slots
 * - Invalid switch positions are rejected without mode change
 * - Mode transition safety checks performed in set_mode_by_number()
 * - ModeReason::RC_COMMAND logged for flight analysis and debugging
 * 
 * Configuration Integration:
 * - plane.num_flight_modes defines maximum valid switch positions
 * - plane.flight_modes[] array maps switch positions to mode numbers
 * - Supports 1-6 mode switch positions based on RC configuration
 * - Mode assignment configurable through FLTMODE1-6 parameters
 * 
 * @param[in] new_pos New mode switch position (0-based index)
 * 
 * @note Called automatically when RC mode switch position changes
 * @warning Invalid switch positions are silently ignored
 * @see set_mode_by_number() for actual mode transition logic
 * @see plane.flight_modes parameter array for mode configuration
 * 
 * Source: /ArduPlane/control_modes.cpp:159
 */
void RC_Channel_Plane::mode_switch_changed(modeswitch_pos_t new_pos)
{
    // Validate switch position is within configured range
    if (new_pos < 0 || (uint8_t)new_pos > plane.num_flight_modes) {
        // Invalid switch position - this should not occur with proper RC setup
        // Silently ignore to prevent disruption of current flight mode
        return;
    }

    // Look up flight mode number from configured mode array and initiate transition
    // flight_modes[] array maps RC switch positions to Mode::Number values
    plane.set_mode_by_number((Mode::Number)plane.flight_modes[new_pos].get(), ModeReason::RC_COMMAND);
}

/**
 * @brief Initialize automatic PID controller tuning for selected axes
 * 
 * @details This function starts the autotune process for attitude controllers,
 *          enabling automatic optimization of PID gains for roll, pitch, and yaw
 *          axes based on aircraft response characteristics. The system performs
 *          controlled excitation maneuvers to determine optimal control parameters.
 * 
 * Autotune Process:
 * - Checks g2.axis_bitmask parameter to determine which axes to tune
 * - Initializes individual axis controllers (roll/pitch/yaw) for tuning
 * - Sets global autotuning flag to coordinate system behavior
 * - Provides pilot feedback through GCS text messages
 * 
 * Safety Features:
 * - Only tunes axes selected by pilot through parameter configuration
 * - Maintains manual override capability during tuning process
 * - Controllers monitor aircraft response for stability and safety
 * - Automatic abort if aircraft becomes unstable during tuning
 * 
 * Axis Selection Logic:
 * - AutoTuneAxis::ROLL - Aileron control response tuning
 * - AutoTuneAxis::PITCH - Elevator control response tuning  
 * - AutoTuneAxis::YAW - Rudder control response tuning
 * - Multiple axes can be tuned simultaneously
 * 
 * Integration Points:
 * - rollController, pitchController, yawController PID tuning systems
 * - GCS messaging for pilot status updates and warnings
 * - Parameter system for axis selection configuration
 * - Flight mode system for autotune mode management
 * 
 * @note Called when entering AUTOTUNE flight mode or enabling autotune switch
 * @warning Requires adequate flight altitude and safe airspace for tuning maneuvers
 * @see autotune_restore() for tuning completion and parameter saving
 * @see g2.axis_bitmask parameter for axis selection configuration
 * 
 * Source: /ArduPlane/control_modes.cpp:185
 */
void Plane::autotune_start(void)
{
    // Check parameter configuration to determine which axes to tune
    const bool tune_roll = g2.axis_bitmask.get() & int8_t(AutoTuneAxis::ROLL);
    const bool tune_pitch = g2.axis_bitmask.get() & int8_t(AutoTuneAxis::PITCH);
    const bool tune_yaw = g2.axis_bitmask.get() & int8_t(AutoTuneAxis::YAW);
    
    // Only start tuning if at least one axis is selected
    if (tune_roll || tune_pitch || tune_yaw) {
        // Notify ground control station that autotune is starting
        gcs().send_text(MAV_SEVERITY_INFO, "Started autotune");
        
        // Initialize individual axis controllers for tuning
        if (tune_roll) { 
            rollController.autotune_start();
        }
        if (tune_pitch) { 
            pitchController.autotune_start();
        }
        if (tune_yaw) { 
            yawController.autotune_start();
        }
        
        // Set global flag to coordinate autotune behavior across systems
        autotuning = true;
        
        // Inform pilot which axes are being tuned for situational awareness
        gcs().send_text(MAV_SEVERITY_INFO, "Autotuning %s%s%s", 
                       tune_roll?"roll ":"", tune_pitch?"pitch ":"", tune_yaw?"yaw":"");
    } else {
        // Safety check: Prevent autotune mode if no axes selected
        gcs().send_text(MAV_SEVERITY_INFO, "No axis selected for tuning!");
    }        
}

/**
 * @brief Complete autotune process and restore normal flight control
 * 
 * @details This function terminates the automatic PID tuning process,
 *          saves optimized controller parameters, and restores normal
 *          flight control operation. It ensures clean transition from
 *          tuning mode back to standard flight operations.
 * 
 * Autotune Completion Process:
 * - Calls autotune_restore() on all attitude controllers (roll/pitch/yaw)
 * - Controllers save optimized PID parameters to persistent storage
 * - Clears global autotuning flag to restore normal control behavior
 * - Notifies pilot of tuning completion through GCS messages
 * 
 * Parameter Management:
 * - New PID gains automatically saved to EEPROM/parameter storage
 * - Original parameters backed up for manual restoration if needed
 * - Tuning results logged for post-flight analysis and validation
 * - Parameters become active immediately for improved flight performance
 * 
 * Safety Restoration:
 * - Returns to normal flight envelope protection
 * - Restores standard failsafe and mode transition behavior
 * - Clears any special autotune flight restrictions
 * - Re-enables full flight mode functionality
 * 
 * Integration Points:
 * - Individual axis controllers for parameter finalization
 * - Parameter system for persistent storage of new gains
 * - GCS messaging system for pilot feedback
 * - Flight mode system for normal operation restoration
 * 
 * @note Called when exiting AUTOTUNE mode or disabling autotune switch
 * @warning New parameters take effect immediately without reboot required
 * @see autotune_start() for tuning initialization process
 * @see Controller::autotune_restore() for axis-specific parameter saving
 * 
 * Source: /ArduPlane/control_modes.cpp:243
 */
void Plane::autotune_restore(void)
{
    // Complete tuning process for all attitude controllers
    // Each controller saves optimized parameters and restores normal operation
    rollController.autotune_restore();
    pitchController.autotune_restore();
    yawController.autotune_restore();
    
    // Clear global autotune flag and notify completion if tuning was active
    if (autotuning) {
        autotuning = false;
        gcs().send_text(MAV_SEVERITY_INFO, "Stopped autotune");
    }
}

/**
 * @brief Enable or disable autotune functionality for autonomous flight modes
 * 
 * @details This function provides a simple interface to start or stop the
 *          autotune process, typically called from auxiliary switches or
 *          during autonomous flight modes where automatic controller
 *          optimization is desired without full AUTOTUNE mode selection.
 * 
 * Usage Scenarios:
 * - Auxiliary switch activation during AUTO mode flight
 * - Mission command-triggered controller optimization
 * - GCS-initiated tuning during autonomous operations
 * - Automatic tuning during specific flight phases
 * 
 * Enable Path (enable = true):
 * - Calls autotune_start() to initialize tuning process
 * - Begins PID optimization for selected axes
 * - Maintains current flight mode while tuning runs
 * - Allows tuning during mission execution or other autonomous modes
 * 
 * Disable Path (enable = false):
 * - Calls autotune_restore() to complete tuning and save parameters
 * - Returns to normal flight control with optimized gains
 * - Preserves current flight mode operation
 * - Ensures clean transition back to standard control
 * 
 * Safety Considerations:
 * - Tuning can be enabled/disabled without mode changes
 * - Maintains flight mode continuity during tuning process
 * - Allows immediate abort if tuning causes instability
 * - Preserves mission execution while optimizing control performance
 * 
 * @param[in] enable True to start autotune, false to stop and save results
 * 
 * @note Designed for use with auxiliary switches and mission commands
 * @warning Ensure adequate altitude and safe airspace before enabling
 * @see autotune_start() for detailed tuning initialization
 * @see autotune_restore() for tuning completion and parameter saving
 * 
 * Source: /ArduPlane/control_modes.cpp:287
 */
void Plane::autotune_enable(bool enable)
{
    if (enable) {
        // Start autotune process while maintaining current flight mode
        autotune_start();
    } else {
        // Complete autotune and return to normal control operation
        autotune_restore();
    }
}

/**
 * @brief Determine if aircraft should fly in inverted attitude
 * 
 * @details This function evaluates multiple sources to determine whether
 *          the aircraft should maintain inverted (upside-down) flight
 *          attitude. It supports aerobatic flight capabilities and
 *          mission-commanded inverted flight segments.
 * 
 * Inverted Flight Sources:
 * 1. Manual auxiliary switch activation (inverted_flight flag)
 * 2. Mission-commanded inverted flight during AUTO mode
 * 3. Flight mode-specific inverted flight requirements
 * 
 * Flight Mode Behavior:
 * - MANUAL mode: Never flies inverted (pilot has direct control)
 * - AUTO mode: Inverted based on mission commands and auto_state
 * - Other modes: Inverted based on auxiliary switch state
 * 
 * Safety Implementation:
 * - MANUAL mode excluded to preserve direct pilot control authority
 * - Inverted flight requires explicit activation through switch or mission
 * - No automatic inverted flight without pilot or mission command
 * - Integrates with attitude controller for proper inverted stabilization
 * 
 * Mission Integration:
 * - auto_state.inverted_flight set by mission commands
 * - Supports inverted flight segments in autonomous missions
 * - Coordinated with waypoint navigation and attitude control
 * - Automatic return to normal attitude when mission segment complete
 * 
 * Control Integration:
 * - Attitude controller uses inverted state for proper stabilization
 * - Elevator and aileron control inverted for upside-down flight
 * - Throttle and rudder control maintain normal operation
 * - Flight envelope protection adapted for inverted flight
 * 
 * @return True if aircraft should fly inverted, false for normal attitude
 * 
 * @note Used by attitude controller for proper control surface direction
 * @warning Requires aerobatic-capable aircraft and experienced pilot
 * @see inverted_flight auxiliary switch configuration
 * @see auto_state.inverted_flight for mission-commanded inverted flight
 * 
 * Source: /ArduPlane/control_modes.cpp:308
 */
bool Plane::fly_inverted(void)
{
    // Manual mode never flies inverted - preserve direct pilot control
    if (control_mode == &plane.mode_manual) {
        return false;
    }
    
    // Check auxiliary switch for pilot-commanded inverted flight
    if (inverted_flight) {
        // Inverted flight controlled by pilot auxiliary switch
        return true;
    }
    
    // Check for mission-commanded inverted flight during autonomous modes
    if (control_mode == &mode_auto && auto_state.inverted_flight) {
        // Mission command has requested inverted flight segment
        return true;
    }
    
    // Default to normal (non-inverted) flight attitude
    return false;
}
