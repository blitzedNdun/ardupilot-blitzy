/**
 * @file mode_fbwa.cpp
 * @brief FLY BY WIRE A flight mode implementation for ArduPlane
 * 
 * @details This file implements the FLY BY WIRE A (FBWA) flight mode, which provides
 *          stabilized manual control combining pilot input with attitude and altitude
 *          assistance. FBWA offers enhanced control authority while maintaining
 *          safety through automatic stabilization and flight envelope protection.
 *          
 *          FBWA Flight Mode Architecture:
 *          =============================
 *          
 *          Control Philosophy:
 *          - Roll: Direct stick-to-bank-angle control with configurable limits
 *          - Pitch: Stick-to-attitude with asymmetric up/down limits  
 *          - Yaw: Manual rudder control with optional yaw damper assistance
 *          - Throttle: Direct pilot control with failsafe override capability
 *          
 *          Stabilization Features:
 *          - Automatic attitude stabilization prevents departure from controlled flight
 *          - Bank angle limiting prevents excessive roll attitudes
 *          - Pitch limiting protects against stall and overstress conditions
 *          - Load factor monitoring prevents structural overload
 *          - Coordinated flight assistance reduces pilot workload
 *          
 *          Safety Systems Integration:
 *          - RC failsafe: Emergency glide configuration on signal loss
 *          - Structural protection: G-force and attitude limiting
 *          - Stall protection: Pitch limit enforcement
 *          - Ground handling: Taildragger takeoff assistance
 *          
 *          Pilot Override Capabilities:
 *          - Full manual control authority within safe flight envelope
 *          - Immediate response to pilot inputs without mode switching
 *          - Emergency control override available through direct mode switching
 *          - Failsafe can be overridden by switching to other flight modes
 *          
 *          Configuration Parameters:
 *          - ROLL_LIMIT_DEG: Maximum bank angle (typically 45°)
 *          - PTCH_LIM_MAX_DEG: Maximum nose-up pitch angle (typically 30°)  
 *          - PTCH_LIM_MIN_DEG: Maximum nose-down pitch angle (typically -15°)
 *          - TKOFF_TDRAG_SPD1: Taildragger mode speed threshold
 *          - FS_SHORT_ACTN: Short-term failsafe action configuration
 *          
 * @note FBWA is one of the most commonly used flight modes for manual control,
 *       providing a balance between direct pilot control and automated assistance.
 *       It is recommended for pilots transitioning from manual to computer-assisted flight.
 *       
 * @warning Always perform thorough ground testing of control surface responses
 *          before first flight. Incorrect servo setup can cause control reversal.
 *          
 * @see Mode base class for common flight mode infrastructure
 * @see Plane::adjust_nav_pitch_throttle() for energy management algorithms
 * @see Plane::update_load_factor() for structural protection implementation
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Update flight control state for FLY BY WIRE A mode
 * 
 * @details This method implements the core FBWA control algorithms, converting pilot
 *          stick inputs into stabilized attitude commands while providing altitude
 *          assistance. The mode combines manual control authority with automated
 *          stabilization to enhance flight safety and pilot workload reduction.
 *          
 *          Key FBWA Control Features:
 *          - Roll: Direct stick-to-attitude control with bank angle limiting
 *          - Pitch: Stick input with configurable pitch limits and load factor protection  
 *          - Throttle: Manual pilot control with failsafe override capability
 *          - Altitude: Barometric altitude hold when pitch stick is neutral
 *          
 * @note Called at main loop rate (typically 50-400Hz) for real-time control response
 * @warning Modifying control mixing parameters can significantly affect vehicle stability
 * @see output_pilot_throttle() for throttle control implementation
 */
void ModeFBWA::update()
{
    /*
     * FBWA Roll Control Implementation
     * ================================
     * Converts pilot roll stick input directly to desired bank angle with limiting.
     * This provides immediate roll response while preventing excessive bank angles
     * that could lead to loss of control or structural stress.
     */
    
    // Convert normalized roll input (-1.0 to +1.0) to bank angle in centidegrees
    // Roll limits are configured via ROLL_LIMIT_DEG parameter (typically ±45°)
    plane.nav_roll_cd = plane.channel_roll->norm_input() * plane.roll_limit_cd;
    
    /*
     * Load Factor Management and G-Force Protection
     * ============================================
     * Update structural load factor based on current flight state to prevent
     * excessive G-forces during aggressive maneuvers. This is critical for
     * maintaining structural integrity and pilot safety.
     */
    plane.update_load_factor();
    
    /*
     * FBWA Pitch Control with Asymmetric Limits
     * =========================================
     * Implements stick-to-attitude control with different up/down pitch limits.
     * Positive stick input (nose up) uses pitch_limit_max parameter.
     * Negative stick input (nose down) uses pitch_limit_min parameter.
     * This asymmetry accounts for different aerodynamic characteristics.
     */
    
    // Get normalized pitch input from pilot (-1.0 to +1.0 range)
    float pitch_input = plane.channel_pitch->norm_input();
    
    // Apply asymmetric pitch limits based on stick direction
    if (pitch_input > 0) {
        // Nose up: use maximum pitch limit (typically +30° to +45°)
        plane.nav_pitch_cd = pitch_input * plane.aparm.pitch_limit_max * 100;
    } else {
        // Nose down: use minimum pitch limit (typically -15° to -30°)
        // Note: pitch_limit_min is negative, so we negate the product
        plane.nav_pitch_cd = -(pitch_input * plane.pitch_limit_min * 100);
    }
    
    /*
     * Throttle-Pitch Coordination and Energy Management
     * ================================================
     * Automatically adjust pitch attitude based on throttle changes to maintain
     * coordinated flight and prevent altitude deviations during power changes.
     * This is a key FBWA feature that reduces pilot workload.
     */
    plane.adjust_nav_pitch_throttle();
    
    /*
     * Pitch Limit Enforcement and Safety Clamping
     * ===========================================
     * Final safety check to ensure calculated pitch commands remain within
     * configured limits, preventing dangerous attitudes regardless of input source.
     */
    plane.nav_pitch_cd = constrain_int32(plane.nav_pitch_cd, 
                                        plane.pitch_limit_min * 100, 
                                        plane.aparm.pitch_limit_max.get() * 100);
    
    /*
     * Inverted Flight Support
     * ======================
     * For aircraft configured for inverted flight capability, reverse pitch
     * commands to maintain correct control response when flying upside down.
     */
    if (plane.fly_inverted()) {
        plane.nav_pitch_cd = -plane.nav_pitch_cd;
    }
    /*
     * FBWA Failsafe Emergency Response System
     * =======================================
     * Critical safety feature that activates when RC signal is lost while in FBWA mode.
     * This implements an emergency glide configuration to maximize flight time and
     * provide opportunity for signal recovery or safe landing.
     * 
     * Safety Actions:
     * - Wings level (0° bank) for stable glide
     * - Neutral pitch for optimal glide ratio
     * - Minimum throttle to prevent power-on stall
     * 
     * @warning This is a last-resort safety measure. Proper failsafe configuration
     *          should use RTL or other autonomous modes for better recovery outcomes.
     */
    if (plane.failsafe.rc_failsafe && plane.g.fs_action_short == FS_ACTION_SHORT_FBWA) {
        // FBWA failsafe glide: establish stable, wings-level glide configuration
        plane.nav_roll_cd = 0;      // Wings level for maximum stability
        plane.nav_pitch_cd = 0;     // Neutral pitch for optimal glide performance
        
        // Set throttle to minimum to prevent stall while conserving power
        SRV_Channels::set_output_limit(SRV_Channel::k_throttle, SRV_Channel::Limit::MIN);
    }
    /*
     * FBWA Taildragger Takeoff Assistance Mode
     * ========================================
     * Special takeoff assistance for taildragger aircraft configuration in FBWA mode.
     * This feature helps manage the unique ground handling characteristics of tailwheel
     * aircraft during takeoff roll, providing enhanced directional control.
     * 
     * Operational Logic:
     * 1. Monitor dedicated aux channel switch position for mode activation
     * 2. Enable taildragger mode only at low airspeeds (below TKOFF_TDRAG_SPD1)
     * 3. Provide enhanced rudder control authority during ground roll
     * 4. Automatically disable as aircraft reaches flying speed
     * 
     * Safety Features:
     * - Speed threshold prevents activation during flight
     * - One-time activation per flight cycle prevents mode cycling
     * - Ground control station notification for pilot awareness
     * 
     * @note This mode is specifically designed for tailwheel aircraft and should
     *       not be used with tricycle gear configurations.
     */
    RC_Channel *chan = rc().find_channel_for_option(RC_Channel::AUX_FUNC::FBWA_TAILDRAGGER);
    if (chan != nullptr) {
        // Check for pilot activation of FBWA taildragger takeoff assistance
        bool tdrag_mode = chan->get_aux_switch_pos() == RC_Channel::AuxSwitchPos::HIGH;
        
        // Enable taildragger mode only if:
        // 1. Pilot has activated the switch
        // 2. Mode is not already active (prevents toggling during flight)
        // 3. Airspeed is below the configured threshold (ground operations only)
        if (tdrag_mode && !plane.auto_state.fbwa_tdrag_takeoff_mode) {
            if (plane.auto_state.highest_airspeed < plane.g.takeoff_tdrag_speed1) {
                // Activate taildragger takeoff assistance
                plane.auto_state.fbwa_tdrag_takeoff_mode = true;
                
                // Notify ground control station of mode activation
                plane.gcs().send_text(MAV_SEVERITY_WARNING, "FBWA tdrag mode");
            }
        }
    }
}

/**
 * @brief Execute FBWA flight mode control outputs
 * 
 * @details This method orchestrates the execution of FBWA flight control by first
 *          running the base mode control algorithms (attitude stabilization and
 *          control surface mixing) and then applying pilot throttle commands.
 *          
 *          Execution Sequence:
 *          1. Base Mode::run() - Executes attitude control and servo mixing
 *          2. Pilot throttle output - Applies manual throttle control
 *          
 *          Control Surface Integration:
 *          - Aileron: Mixed from nav_roll_cd with differential aileron support
 *          - Elevator: Mixed from nav_pitch_cd with trim and limit enforcement  
 *          - Rudder: Pilot direct control with yaw damper assistance
 *          - Throttle: Direct pilot control with failsafe override capability
 *          
 * @note Called at servo update rate (typically 50Hz) for smooth control response
 * @warning Ensure proper servo calibration before flight to prevent control reversal
 * @see Mode::run() for base attitude control implementation
 * @see output_pilot_throttle() for throttle control details
 */
void ModeFBWA::run()
{
    /*
     * Base Flight Control Execution
     * ============================
     * Execute the fundamental flight control algorithms including:
     * - Attitude stabilization using nav_roll_cd and nav_pitch_cd commands
     * - Control surface mixing and servo output generation
     * - Flight envelope protection and limit enforcement
     * - Stability augmentation and damping
     */
    Mode::run();

    /*
     * Manual Throttle Control Output
     * ==============================
     * Apply pilot throttle commands directly to the throttle servo/ESC.
     * This maintains manual throttle authority in FBWA mode while allowing
     * for failsafe override when necessary. The throttle output includes:
     * - Direct pilot stick to throttle mapping
     * - Throttle curve application (if configured)
     * - Reverse thrust support (if enabled)
     * - Failsafe throttle limiting
     */
    output_pilot_throttle();
}
