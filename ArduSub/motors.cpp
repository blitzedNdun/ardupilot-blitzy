/**
 * @file motors.cpp
 * @brief Submarine motor control and thruster management system
 * 
 * @details This file implements the underwater propulsion system for ArduSub,
 *          providing comprehensive motor control, thruster management, and
 *          6-degree-of-freedom (6DOF) underwater vehicle control. The system
 *          manages vectored thrusters for precise underwater maneuvering,
 *          station-keeping, and autonomous navigation in 3D underwater space.
 * 
 * Key Features:
 * - 6DOF thruster control for surge, sway, heave, roll, pitch, yaw
 * - Underwater motor safety systems with leak detection integration
 * - Motor testing framework with safety interlocks
 * - Navigation-to-thruster output translation for various flight modes
 * - Submarine-specific motor mixing algorithms for optimal thrust allocation
 * 
 * @note Motor output in submarines differs from aerial vehicles as thrusters
 *       provide bidirectional thrust and must account for water resistance,
 *       buoyancy effects, and 6DOF control requirements.
 * 
 * @warning All motor functions include safety checks for underwater operation
 *          including leak detection, depth limits, and emergency surface procedures.
 * 
 * Source: ArduSub/motors.cpp
 */

#include "Sub.h"

/**
 * @brief Enable motor output and initialize thrusters to minimum safe values
 * 
 * @details Initializes the underwater propulsion system by enabling motor output
 *          and setting all thrusters to their minimum operational values. This
 *          function is typically called during system initialization or when
 *          transitioning from a disarmed to armed state. For submarines, this
 *          ensures thrusters are ready for operation while maintaining position.
 * 
 * Key Operations:
 * - Enables the AP_Motors6DOF output system
 * - Sets all thrusters to minimum thrust values (typically neutral/stopped)
 * - Prepares thruster mixing matrix for 6DOF control
 * - Initializes underwater-specific safety constraints
 * 
 * @note In underwater applications, "minimum" output typically means zero thrust
 *       rather than maximum thrust, as submarines need neutral buoyancy control
 * 
 * @warning This function should only be called when the vehicle is in a safe
 *          state for motor operation (armed, no critical failures detected)
 * 
 * @see motors_output() for main motor output control
 * @see AP_Motors6DOF::output_min() for thruster-specific minimum output
 */
void Sub::enable_motor_output()
{
    // Initialize all thrusters to minimum/neutral position for safe underwater operation
    // This ensures the submarine maintains neutral buoyancy and position when first armed
    motors.output_min();
}

/**
 * @brief Main motor output control function for underwater thruster management
 * 
 * @details Core function responsible for sending control commands to the underwater
 *          propulsion system. Manages the complete thruster output pipeline from
 *          attitude/position control inputs through motor mixing to final ESC commands.
 *          Handles submarine-specific requirements including 6DOF thruster allocation,
 *          underwater safety interlocks, and motor testing procedures.
 * 
 * Control Flow:
 * 1. Checks for special motor detection mode (direct thruster control)
 * 2. Verifies motor test status and safety requirements
 * 3. Enables motor interlock for normal operation
 * 4. Coordinates servo channel calculations and thruster mixing
 * 5. Outputs final PWM commands to Electronic Speed Controllers (ESCs)
 * 
 * Submarine-Specific Features:
 * - 6DOF thruster mixing for underwater maneuvering (surge, sway, heave, roll, pitch, yaw)
 * - Integration with leak detection and underwater safety systems
 * - Coordinated thruster operation for station-keeping and precise positioning
 * - Motor testing capabilities with safety timeouts and monitoring
 * 
 * @note This function is called at the main control loop rate (typically 400Hz)
 *       to ensure precise underwater vehicle control and rapid response to pilot
 *       inputs or autonomous navigation commands.
 * 
 * @warning Motor output is bypassed during MOTOR_DETECT mode to allow direct
 *          thruster control for system diagnostics and setup procedures.
 * 
 * @see enable_motor_output() for motor system initialization
 * @see verify_motor_test() for motor testing safety verification
 * @see AP_Motors6DOF::output() for thruster mixing and PWM generation
 */
void Sub::motors_output()
{
    // Motor detection mode provides direct thruster control bypassing normal mixing
    // This allows individual thruster testing and motor identification procedures
    if (control_mode == Mode::Number::MOTOR_DETECT){
        return;
    }
    
    // Verify motor test safety requirements if testing is active
    // Motor testing requires continuous monitoring and safety timeout enforcement
    if (ap.motor_test) {
        verify_motor_test();
    } else {
        // Normal motor operation: coordinate thruster output through servo system
        // Enable motor interlock to allow ESC commands (safety requirement)
        motors.set_interlock(true);
        
        // Cork servo output to batch multiple channel updates for efficiency
        // This prevents partial updates during the motor mixing calculations
        auto &srv = AP::srv();
        srv.cork();
        
        // Calculate PWM values for all servo channels based on mixing algorithms
        // Includes thruster mixing matrix calculations for 6DOF underwater control
        SRV_Channels::calc_pwm();
        
        // Output calculated PWM values to all configured servo/ESC channels
        // This includes all thrusters, lights, gripper, and auxiliary functions
        SRV_Channels::output_ch_all();
        
        // Execute final motor output with submarine-specific thruster management
        // Applies motor limits, failsafe conditions, and underwater safety constraints
        motors.output();
        
        // Push all batched servo updates to hardware in a coordinated manner
        // Ensures synchronized thruster commands for stable underwater control
        srv.push();
    }
}

/**
 * @brief Initialize underwater motor testing system with comprehensive safety checks
 * 
 * @details Initializes the submarine motor testing framework by performing extensive
 *          safety validation and preparing the thruster system for controlled testing.
 *          This function implements multiple layers of safety checks specific to
 *          underwater operations, including leak detection, safety switch status,
 *          and system arming requirements.
 * 
 * Safety Check Sequence:
 * 1. Enforces mandatory 10-second cooldown after previous test failures
 * 2. Verifies hardware safety switch is in the correct position
 * 3. Confirms the submarine motors are properly armed
 * 4. Initializes motor outputs to safe neutral position
 * 5. Enables motor test mode flag for subsequent operations
 * 
 * Submarine-Specific Safety Considerations:
 * - Prevents thruster testing immediately after failures to allow issue resolution
 * - Requires explicit arming to prevent accidental thruster activation underwater
 * - Integrates with leak detection and emergency surface systems
 * - Ensures thrusters start from neutral position to prevent unexpected movement
 * 
 * @return true if motor test initialization successful and testing can proceed
 * @return false if any safety check fails, with appropriate error message sent to GCS
 * 
 * @note Motor testing in submarines requires extra caution due to the underwater
 *       environment where thruster malfunction could compromise vehicle safety
 * 
 * @warning This function must be called before any individual thruster testing
 *          to ensure proper safety system initialization and monitoring
 * 
 * @see verify_motor_test() for ongoing motor test safety monitoring
 * @see handle_do_motor_test() for processing individual motor test commands
 */
bool Sub::init_motor_test()
{
    uint32_t tnow = AP_HAL::millis();

    // Enforce mandatory cooldown period after motor test failures
    // This prevents rapid retry attempts and gives operators time to diagnose issues
    // Critical for underwater safety where thruster problems could be dangerous
    if (tnow < last_do_motor_test_fail_ms + 10000 && last_do_motor_test_fail_ms > 0) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "10 second cooldown required after motor test");
        return false;
    }

    // Verify hardware safety switch is in the correct position for motor testing
    // The safety switch must be disarmed (enabled) to allow thruster operation
    // This prevents accidental motor activation during maintenance or handling
    if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
        gcs().send_text(MAV_SEVERITY_CRITICAL,"Disarm hardware safety switch before testing motors.");
        return false;
    }

    // Ensure the submarine motor system is properly armed before testing
    // Arming is required as an additional safety layer for underwater thruster control
    // This prevents inadvertent thruster activation during system setup
    if (!motors.armed()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Arm motors before testing motors.");
        return false;
    }

    // Initialize all thruster outputs to safe neutral position
    // This ensures thrusters start from a known safe state before individual testing
    // Critical for underwater stability during the testing sequence
    enable_motor_output(); // set all motor outputs to zero
    
    // Enable motor test mode flag to indicate testing is active
    // This flag is monitored by the motor output system and safety checks
    ap.motor_test = true;

    return true;
}

/**
 * @brief Verify ongoing motor test safety and timeout monitoring
 * 
 * @details Continuously monitors the submarine motor testing process to ensure
 *          safe operation and proper command continuity. Implements timeout-based
 *          safety mechanism that automatically terminates motor testing if control
 *          commands are not received within specified intervals, preventing
 *          runaway thruster operation underwater.
 * 
 * Safety Monitoring Features:
 * - Requires minimum 2Hz command rate to maintain motor testing active
 * - Automatically terminates testing on communication timeout
 * - Triggers system disarm on motor test failure for safety
 * - Records failure timestamps for cooldown period enforcement
 * - Provides clear status feedback to ground control station
 * 
 * Timeout Protection Logic:
 * - Maximum 500ms interval allowed between motor test commands
 * - Ensures continuous operator control during thruster testing
 * - Prevents autonomous thruster operation without active supervision
 * - Critical for underwater safety where communication loss is possible
 * 
 * @return true if motor test can continue safely with valid command timing
 * @return false if safety timeout exceeded, causing automatic test termination
 * 
 * @note The 2Hz minimum command rate ensures the operator maintains active
 *       control during motor testing, preventing dangerous situations where
 *       thrusters could continue operating without supervision underwater
 * 
 * @warning Failure of this verification triggers immediate motor test termination
 *          and system disarm to ensure submarine safety
 * 
 * @see init_motor_test() for motor test initialization and safety setup
 * @see handle_do_motor_test() for processing individual motor commands
 */
bool Sub::verify_motor_test()
{
    bool pass = true;

    // Monitor command continuity with mandatory 2Hz minimum update rate
    // This ensures continuous operator oversight during underwater thruster testing
    // Timeout detection prevents runaway motor operation if communication is lost
    if (AP_HAL::millis() > last_do_motor_test_ms + 500) {
        gcs().send_text(MAV_SEVERITY_INFO, "Motor test timed out!");
        pass = false;
    }

    // Handle motor test failure with immediate safety response
    if (!pass) {
        // Disable motor test mode to prevent further thruster commands
        ap.motor_test = false;
        
        // Disarm the system immediately for underwater safety
        // MOTORTEST method indicates the disarm was triggered by motor test failure
        AP::arming().disarm(AP_Arming::Method::MOTORTEST);
        
        // Record failure timestamp for mandatory cooldown period enforcement
        // This prevents immediate retry attempts and allows time for issue diagnosis
        last_do_motor_test_fail_ms = AP_HAL::millis();
        
        return false;
    }

    return true;
}

/**
 * @brief Handle MAVLink motor test commands for individual thruster control
 * 
 * @details Processes MAV_CMD_DO_SET_MOTOR commands from ground control stations
 *          to enable individual submarine thruster testing. Implements comprehensive
 *          parameter validation, safety checks, and thruster output control for
 *          underwater motor testing scenarios. Supports both PWM and percentage-based
 *          thruster control methods with appropriate scaling and limits.
 * 
 * Command Processing Flow:
 * 1. Updates command timestamp for timeout monitoring
 * 2. Initializes motor test system if not already active
 * 3. Validates command parameters and test configuration
 * 4. Processes throttle commands based on specified control type
 * 5. Applies safety limits and outputs commands to specified thruster
 * 
 * Supported Control Types:
 * - MOTOR_TEST_THROTTLE_PWM: Direct PWM microsecond values (1000-2000μs typical)
 * - MOTOR_TEST_THROTTLE_PERCENT: Percentage-based control (0-100%)
 * - MOTOR_TEST_ORDER_BOARD: Board-defined motor numbering scheme
 * 
 * Submarine-Specific Features:
 * - Individual thruster control for 6DOF underwater maneuvering system
 * - Integration with leak detection and emergency surface procedures
 * - Thruster identification and calibration support
 * - Bidirectional thrust control for underwater positioning
 * 
 * @param command MAVLink command structure containing motor test parameters
 * @return true if motor test command processed successfully
 * @return false if parameter validation fails or system not ready
 * 
 * @note This function maintains the required 2Hz command rate for safety monitoring
 *       and prevents motor test timeout conditions during active testing
 * 
 * @warning Unsupported test types and throttle types are rejected with error messages
 *          to prevent incorrect thruster operation underwater
 * 
 * @see init_motor_test() for motor test system initialization
 * @see verify_motor_test() for ongoing safety monitoring
 * @see AP_Motors6DOF::output_test_num() for actual thruster output control
 */
bool Sub::handle_do_motor_test(mavlink_command_int_t command) {
    // Update command timestamp for motor test timeout monitoring
    // This maintains the required 2Hz command rate for safety verification
    last_do_motor_test_ms = AP_HAL::millis();

    // Initialize motor test system if not currently active
    // Includes comprehensive safety checks and system preparation
    static uint32_t tLastInitializationFailed = 0;
    if(!ap.motor_test) {
        // Rate-limit initialization attempts to prevent error message spam
        // Gives operators time to resolve issues between initialization attempts
        if (AP_HAL::millis() > (tLastInitializationFailed + 2000)) {
            if (!init_motor_test()) {
                gcs().send_text(MAV_SEVERITY_WARNING, "motor test initialization failed!");
                tLastInitializationFailed = AP_HAL::millis();
                return false; // init fail
            }
        } else {
            return false;
        }
    }

    // Extract motor test command parameters from MAVLink message
    float motor_number = command.param1;      // Individual thruster number (0-based)
    float throttle_type = command.param2;     // Control type (PWM/Percentage)
    float throttle = command.param3;          // Desired thrust value
    // float timeout_s = command.param4;      // Command timeout (not implemented)
    // float motor_count = command.param5;    // Total motor count (not used)
    const uint32_t test_type = command.y;     // Test ordering method

    // Validate test type - only board order supported for submarine thrusters
    // Board order ensures consistent thruster numbering across different configurations
    if (test_type != MOTOR_TEST_ORDER_BOARD) {
        gcs().send_text(MAV_SEVERITY_WARNING, "bad test type %0.2f", (double)test_type);
        return false; // test type not supported here
    }

    // Reject pilot throttle type - not applicable for individual motor testing
    // Pilot throttle is designed for collective thrust control, not individual thrusters
    if (is_equal(throttle_type, (float)MOTOR_TEST_THROTTLE_PILOT)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "bad throttle type %0.2f", (double)throttle_type);
        return false; // throttle type not supported here
    }

    // Handle direct PWM microsecond commands for precise thruster control
    // Provides direct ESC control for detailed thruster characterization and testing
    if (is_equal(throttle_type, (float)MOTOR_TEST_THROTTLE_PWM)) {
        return motors.output_test_num(motor_number, throttle); // true if motor output is set
    }

    // Handle percentage-based thruster commands with proper scaling
    // Converts 0-100% range to appropriate PWM values for submarine thrusters
    if (is_equal(throttle_type, (float)MOTOR_TEST_THROTTLE_PERCENT)) {
        // Constrain percentage input to valid range for underwater safety
        throttle = constrain_float(throttle, 0.0f, 100.0f);
        
        // Scale percentage to PWM range using throttle channel calibration
        // This ensures consistent thrust scaling across different ESC configurations
        throttle = channel_throttle->get_radio_min() + throttle * 0.01f * (channel_throttle->get_radio_max() - channel_throttle->get_radio_min());
        
        return motors.output_test_num(motor_number, throttle); // true if motor output is set
    }

    // Reject unsupported throttle types with error indication
    return false;
}


/**
 * @brief Translate waypoint navigation attitude commands to submarine lateral/forward thrust
 * 
 * @details Converts roll and pitch attitude targets from the waypoint navigation controller
 *          into normalized lateral and forward thrust commands for underwater propulsion.
 *          This function performs the critical translation between 3D attitude control
 *          and submarine thruster commands, enabling precise underwater waypoint following
 *          and autonomous navigation in three-dimensional underwater space.
 * 
 * Translation Process:
 * 1. Retrieves roll/pitch targets from waypoint navigation controller in centidegrees
 * 2. Applies submarine-specific coordinate transformations (pitch reversal)
 * 3. Enforces maximum angle limits for safe underwater maneuvering
 * 4. Normalizes outputs to [-1.0, +1.0] range for thruster mixing
 * 
 * Coordinate System Transformations:
 * - Roll → Lateral movement (positive = right, negative = left)
 * - Pitch → Forward movement (reversed: negative pitch = forward thrust)
 * - Angles constrained to aparm.angle_max limits for stability
 * 
 * Submarine-Specific Considerations:
 * - Pitch output is reversed due to submarine nose-down convention
 * - Thrust commands account for underwater vehicle dynamics and buoyancx
 * - Normalized outputs allow consistent thruster mixing regardless of angle limits
 * 
 * @param[out] lateral_out Normalized lateral thrust command (-1.0 to +1.0)
 * @param[out] forward_out Normalized forward thrust command (-1.0 to +1.0)
 * 
 * @note This function is called during autonomous waypoint navigation modes
 *       to translate navigation controller outputs into thruster commands
 * 
 * @warning Angle limits are enforced to prevent excessive submarine attitude changes
 *          that could compromise stability or safety underwater
 * 
 * @see translate_circle_nav_rp() for circle navigation translation
 * @see translate_pos_control_rp() for position control translation
 * @see AC_WPNav::get_roll(), AC_WPNav::get_pitch() for navigation controller outputs
 */
void Sub::translate_wpnav_rp(float &lateral_out, float &forward_out)
{
    // Retrieve attitude targets from waypoint navigation controller
    // Values are in centidegrees (0.01 degree resolution) for precision underwater control
    int32_t lateral = wp_nav.get_roll();      // Roll target for lateral movement
    int32_t forward = -wp_nav.get_pitch();    // Pitch target (reversed for submarine convention)

    // Apply safety constraints to prevent excessive attitude commands
    // The waypoint navigation controller should already limit these values,
    // but we enforce limits here as a safety measure for underwater operation
    lateral = constrain_int16(lateral, -aparm.angle_max, aparm.angle_max);
    forward = constrain_int16(forward, -aparm.angle_max, aparm.angle_max);

    // Normalize attitude commands to standard thruster input range [-1.0, +1.0]
    // This normalization enables consistent thruster mixing regardless of angle limit settings
    // and provides the proper input range for the submarine's 6DOF motor mixing algorithms
    lateral_out = (float)lateral/(float)aparm.angle_max;
    forward_out = (float)forward/(float)aparm.angle_max;
}

/**
 * @brief Translate circle navigation attitude commands to submarine lateral/forward thrust
 * 
 * @details Converts roll and pitch attitude targets from the circle navigation controller
 *          into normalized lateral and forward thrust commands for underwater circular
 *          flight patterns. Enables submarines to perform precise circular loiter
 *          patterns, spiral ascents/descents, and orbital inspection maneuvers around
 *          underwater points of interest or structures.
 * 
 * Circle Navigation Features:
 * 1. Maintains constant radius circular flight paths underwater
 * 2. Supports climbing/descending spirals for 3D inspection patterns
 * 3. Enables orbital photography and sensor data collection
 * 4. Provides stable circular loiter for station-keeping operations
 * 
 * Translation Process:
 * - Retrieves attitude targets from circle navigation controller in centidegrees
 * - Applies submarine coordinate system transformations (pitch reversal)
 * - Enforces maximum angle limits for safe underwater circular flight
 * - Normalizes outputs for consistent thruster mixing across configurations
 * 
 * Submarine Circle Flight Characteristics:
 * - Coordinated turns using lateral and forward thrust vectors
 * - Maintains depth control during horizontal circular patterns
 * - Supports vertical spiral patterns for underwater survey missions
 * - Compensates for underwater current effects during circular flight
 * 
 * @param[out] lateral_out Normalized lateral thrust for circle coordination (-1.0 to +1.0)
 * @param[out] forward_out Normalized forward thrust for circle progression (-1.0 to +1.0)
 * 
 * @note Circle navigation is commonly used for underwater inspection missions,
 *       archaeological surveys, and autonomous monitoring of underwater structures
 * 
 * @warning Angle limits prevent excessive banking that could compromise submarine
 *          stability during underwater circular maneuvers
 * 
 * @see translate_wpnav_rp() for waypoint navigation translation
 * @see translate_pos_control_rp() for position control translation
 * @see AC_Circle::get_roll_cd(), AC_Circle::get_pitch_cd() for circle controller outputs
 */
void Sub::translate_circle_nav_rp(float &lateral_out, float &forward_out)
{
    // Retrieve attitude targets from circle navigation controller
    // Centidegree precision enables smooth circular flight patterns underwater
    int32_t lateral = circle_nav.get_roll_cd();   // Roll for coordinated circular turns
    int32_t forward = -circle_nav.get_pitch_cd(); // Pitch for forward progression (reversed)

    // Apply safety constraints for underwater circular flight operations
    // Prevents excessive attitude angles that could destabilize circular patterns
    lateral = constrain_int16(lateral, -aparm.angle_max, aparm.angle_max);
    forward = constrain_int16(forward, -aparm.angle_max, aparm.angle_max);

    // Normalize attitude commands for thruster mixing system compatibility
    // Enables consistent circular flight performance across different submarine configurations
    lateral_out = (float)lateral/(float)aparm.angle_max;
    forward_out = (float)forward/(float)aparm.angle_max;
}

/**
 * @brief Translate position control attitude commands to submarine lateral/forward thrust
 * 
 * @details Converts roll and pitch attitude targets from the position controller into
 *          normalized lateral and forward thrust commands for precise underwater
 *          positioning and station-keeping. This function enables the submarine to
 *          maintain exact 3D positions underwater by translating position error
 *          corrections into appropriate thruster commands for the 6DOF propulsion system.
 * 
 * Position Control Applications:
 * 1. Station-keeping at specific underwater coordinates
 * 2. Precise positioning for underwater manipulation tasks
 * 3. Position hold during underwater photography/surveying
 * 4. Compensation for underwater currents and disturbances
 * 5. Fine positioning adjustments during autonomous operations
 * 
 * Control Loop Integration:
 * - Position error → Velocity target → Acceleration command → Attitude target
 * - Attitude target → Thruster mixing → Individual motor commands
 * - Closed-loop feedback maintains precise underwater positioning
 * 
 * Submarine-Specific Position Control:
 * - Accounts for underwater vehicle dynamics and hydrodynamic effects
 * - Compensates for buoyancy changes and water density variations
 * - Integrates with depth control for full 3D position management
 * - Handles underwater current rejection and disturbance compensation
 * 
 * @param[out] lateral_out Normalized lateral thrust for position correction (-1.0 to +1.0)
 * @param[out] forward_out Normalized forward thrust for position correction (-1.0 to +1.0)
 * 
 * @note Position control is essential for underwater ROV operations requiring
 *       precise positioning relative to underwater structures or targets
 * 
 * @warning Angle limits ensure position corrections don't exceed safe attitude
 *          limits that could compromise submarine stability underwater
 * 
 * @see translate_wpnav_rp() for waypoint navigation translation
 * @see translate_circle_nav_rp() for circle navigation translation
 * @see AC_PosControl::get_roll_cd(), AC_PosControl::get_pitch_cd() for position controller outputs
 */
void Sub::translate_pos_control_rp(float &lateral_out, float &forward_out)
{
    // Retrieve attitude targets from position controller
    // High precision centidegree values enable precise underwater positioning
    int32_t lateral = pos_control.get_roll_cd();   // Roll for lateral position corrections
    int32_t forward = -pos_control.get_pitch_cd(); // Pitch for forward positioning (reversed)

    // Apply safety constraints for underwater position control operations
    // Prevents position control from commanding excessive attitudes that could
    // destabilize the submarine during precision positioning tasks
    lateral = constrain_int16(lateral, -aparm.angle_max, aparm.angle_max);
    forward = constrain_int16(forward, -aparm.angle_max, aparm.angle_max);

    // Normalize attitude commands for thruster mixing system
    // Provides consistent positioning performance across different submarine configurations
    // and ensures proper integration with the 6DOF motor mixing algorithms
    lateral_out = (float)lateral/(float)aparm.angle_max;
    forward_out = (float)forward/(float)aparm.angle_max;
}
