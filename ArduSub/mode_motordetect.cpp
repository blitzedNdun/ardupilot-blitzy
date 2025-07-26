#include "Sub.h"
#include "stdio.h"

/**
 * @file mode_motordetect.cpp
 * @brief Submarine Motor Detection Mode Implementation
 * 
 * @details This file implements the submarine motor detection mode for ArduSub, 
 *          providing automated thruster direction detection and validation for 
 *          underwater vehicles. The mode systematically tests each thruster to 
 *          determine the correct rotation direction and identifies any reversed 
 *          motor connections.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @warning SAFETY CRITICAL: This mode involves active thruster operation underwater.
 *          Ensure all safety protocols are followed before activation.
 * 
 * @section safety_requirements Safety Requirements
 * - Vehicle must be properly ballasted and neutrally buoyant
 * - Minimum 5 meters clearance from seafloor, obstacles, and other vehicles
 * - Emergency surface capability must be verified before testing
 * - Tether/communication link must be secure and monitored
 * - Safety diver or remote monitoring required during testing
 * - Test area must be clear of marine life and obstacles
 * 
 * @section operation_overview Operation Overview
 * The motor detection mode performs automated thruster testing by:
 * 1. Waiting for vehicle stabilization (gyro product < 0.01 rad²/s²)
 * 2. Applying controlled thrust pulses (300 PWM units, 500ms duration)
 * 3. Analyzing resulting angular motion using IMU gyroscope data
 * 4. Comparing measured response to expected motor angular factors
 * 5. Automatically detecting and correcting reversed motor connections
 * 6. Progressing through all enabled thrusters sequentially
 * 
 * @section validation_procedure Validation Procedure
 * For each thruster, the system:
 * - Tests positive direction first (UP = +1)
 * - If response doesn't match expected angular factors, tests negative direction (DOWN = -1)
 * - If both directions fail validation, aborts with error for manual inspection
 * - Saves correct direction configuration automatically when detected
 * 
 * @section technical_specs Technical Specifications
 * - Stabilization threshold: Gyro magnitude < 0.01 rad²/s² for 500ms
 * - Thrust test duration: 500ms per direction test
 * - Test PWM range: 1500 ± 300 (1200-1800 µs)
 * - Angular rate thresholds: Roll/Pitch ±0.4 rad/s, Yaw ±0.5 rad/s
 * - Maximum test time per motor: ~2-4 seconds (depending on conditions)
 * 
 * @note This mode requires the correct frame configuration and proper ESC connections.
 *       Motor angular factors must be correctly defined in the vehicle configuration.
 */

namespace {

    /**
     * @brief Motor detection state machine states
     * 
     * @details Defines the sequential states for automated thruster detection process.
     *          Each state represents a distinct phase of the testing procedure with
     *          specific timing and validation requirements.
     */
    enum test_state {
        STANDBY,    ///< Initial state - motor detection not active, waiting for initialization
        SETTLING,   ///< Stabilization phase - waiting for vehicle to stop rotating (500ms minimum)
        THRUSTING,  ///< Active thrust phase - applying test thrust to current motor (500ms duration)  
        DETECTING,  ///< Analysis phase - evaluating gyroscope response to determine motor direction
        DONE        ///< Completion state - all motors tested, returning to previous flight mode
    };

    /**
     * @brief Thruster test direction enumeration
     * 
     * @details Defines the two possible thrust directions for motor validation testing.
     *          UP direction tests positive PWM values, DOWN tests negative values.
     * 
     * @warning These values directly affect thrust magnitude calculation:
     *          PWM_output = 1500 + (300 * direction_value)
     */
    enum direction {
        UP = 1,     ///< Positive thrust direction (PWM = 1800µs, forward/upward thrust)
        DOWN = -1   ///< Negative thrust direction (PWM = 1200µs, reverse/downward thrust)
    };

    /// @brief Timer tracking stabilization period start (milliseconds since boot)
    /// @details Used to ensure vehicle remains stable for minimum 500ms before thrust testing
    static uint32_t settling_timer;
    
    /// @brief Timer tracking thrust application start (milliseconds since boot)  
    /// @details Ensures consistent 500ms thrust duration for reliable motor response measurement
    static uint32_t thrusting_timer;
    
    /// @brief Current state machine state (test_state enumeration)
    /// @details Tracks progression through motor detection state sequence
    static uint8_t md_state;
    
    /// @brief Index of currently tested motor (0-based, max AP_MOTORS_MAX_NUM_MOTORS)
    /// @details Incremented after successful detection of each motor direction
    static uint8_t current_motor;
    
    /// @brief Current thrust test direction (UP=+1 or DOWN=-1)
    /// @details Determines PWM signal polarity for current motor test iteration
    static int16_t current_direction;
}

/**
 * @brief Initialize submarine motor detection mode
 * 
 * @details Initializes the motor detection state machine and resets all test parameters
 *          to begin systematic thruster validation. This function prepares the system
 *          for automated motor direction detection across all enabled thrusters.
 * 
 * @param ignore_checks Standard ArduPilot mode initialization parameter (currently unused)
 * 
 * @return true Always returns true - motor detection mode has no initialization prerequisites
 * 
 * @warning Before calling init(), ensure:
 *          - Vehicle is neutrally buoyant and stable
 *          - Minimum 5m clearance from obstacles/seafloor
 *          - Emergency surface procedure is prepared
 *          - All safety observers are in position
 * 
 * @note This function only initializes state variables. Actual motor testing begins
 *       when the mode's run() function is called by the main scheduler.
 * 
 * @section init_sequence Initialization Sequence
 * 1. Reset motor index to first motor (motor 0)
 * 2. Set state machine to STANDBY (awaiting armed condition)
 * 3. Set initial test direction to UP (positive thrust)
 * 4. Clear all timing variables (will be set when testing begins)
 * 
 * @see run() for the main motor detection execution logic
 * @see ModeMotordetect class definition in mode.h
 */
bool ModeMotordetect::init(bool ignore_checks)
{
    // Initialize motor testing sequence starting with first motor
    current_motor = 0;
    
    // Set initial state to standby - actual testing begins when vehicle is armed
    md_state = STANDBY;
    
    // Start with positive thrust direction for first test attempt
    current_direction = UP;
    
    // Return success - motor detection mode has no prerequisites to check
    return true;
}

/**
 * @brief Main execution function for submarine motor detection mode
 * 
 * @details Implements the complete motor detection state machine for underwater vehicles.
 *          This function is called at the main loop rate (typically 400Hz) and manages
 *          the sequential testing of all enabled thrusters to determine correct rotation
 *          directions and identify any reversed motor connections.
 * 
 * @warning CRITICAL SAFETY FUNCTION: This mode actively controls thrusters underwater.
 *          Ensure all safety protocols are established before entering this mode:
 *          - Vehicle must be neutrally buoyant
 *          - Minimum 5m clearance from obstacles/seafloor/surface
 *          - Safety observer monitoring at all times  
 *          - Emergency surface capability verified
 *          - Tether/communication secure and monitored
 * 
 * @section state_machine State Machine Overview
 * The function implements a 5-state sequential testing process:
 * - STANDBY: Initialize motor testing sequence
 * - SETTLING: Wait for vehicle stabilization (gyro < 0.01 rad²/s²)
 * - THRUSTING: Apply test thrust for 500ms
 * - DETECTING: Analyze response and determine motor direction
 * - DONE: Complete testing and return to previous mode
 * 
 * @section safety_monitoring Safety Monitoring
 * - Continuous arming state verification - disarms immediately if vehicle becomes unarmed
 * - All motors forced to neutral (1500µs PWM) when not actively testing
 * - Automatic mode exit and disarming upon completion or failure
 * - State machine reset to STANDBY if arming is lost during testing
 * 
 * @section timing_requirements Timing Requirements
 * - Stabilization: Minimum 500ms with gyro magnitude < 0.01 rad²/s²
 * - Thrust duration: Exactly 500ms per test direction
 * - Total test time per motor: 2-4 seconds depending on vehicle dynamics
 * 
 * @note This function modifies global motor output states and should only be called
 *       when motor detection mode is active and properly initialized.
 */
void ModeMotordetect::run()
{
    /**
     * @brief Safety check - verify vehicle remains armed during testing
     * 
     * @details Critical safety measure ensuring motor detection immediately stops
     *          if the vehicle becomes disarmed for any reason. This prevents
     *          continued thrust output in emergency situations.
     * 
     * @warning If disarmed during testing, all progress is lost and the sequence
     *          must be restarted from the beginning after re-arming.
     */
    if (!motors.armed()) {
        // Set motors to ground idle state for safety
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Force all thrusters to neutral position (1500µs PWM = no thrust)
        // This is critical for underwater safety - prevents uncontrolled thrust
        for(uint8_t i=0; i < AP_MOTORS_MAX_NUM_MOTORS; i++) {
            if (motors.motor_is_enabled(i)) {
                motors.output_test_num(i, 1500);  // Neutral PWM signal
            }
        }
        
        // Reset state machine to standby - testing must restart if re-armed
        md_state = STANDBY;
        return;
    }

    switch(md_state) {
    /**
     * @brief STANDBY State - Initialize motor detection sequence
     * 
     * @details Prepares the system to begin motor detection testing by resetting
     *          all state variables and transitioning to the settling phase.
     *          This state is entered when the mode is first activated or when
     *          starting to test a new motor.
     * 
     * @section standby_actions Standby Actions
     * - Reset test direction to UP (positive thrust first)
     * - Reset motor index to 0 (start with first motor)
     * - Initialize settling timer for stabilization monitoring
     * - Transition immediately to SETTLING state
     * 
     * @note This state executes only once per motor detection sequence
     */
    case STANDBY:
        current_direction = UP;        // Always test positive direction first
        current_motor = 0;             // Start with first enabled motor
        settling_timer = AP_HAL::millis();  // Begin stabilization timing
        md_state = SETTLING;           // Proceed to stabilization phase
        break;

    /**
     * @brief SETTLING State - Vehicle stabilization and preparation phase
     * 
     * @details Critical safety phase ensuring the submarine is stable before applying
     *          test thrust. Monitors vehicle angular rates and requires sustained
     *          stability before proceeding with motor testing.
     * 
     * @section settling_requirements Stabilization Requirements
     * - All motors held at neutral (1500µs PWM) during settling
     * - Gyroscope magnitude must remain below 0.01 rad²/s² threshold
     * - Stability must be maintained for minimum 500ms continuous period
     * - Any motion above threshold resets the 500ms timer
     * 
     * @section settling_rationale Safety Rationale
     * Vehicle stability is essential for accurate motor response measurement.
     * Testing during vehicle motion would produce inaccurate gyroscope readings
     * and could lead to incorrect motor direction determination.
     * 
     * @warning Do not reduce the 0.01 rad²/s² threshold without extensive testing.
     *          Higher thresholds may allow false positive readings from vehicle motion.
     * 
     * @note The 500ms settling time accounts for thruster wake effects and water
     *       movement that may continue after the vehicle appears stationary.
     */
    case SETTLING:
        // SAFETY: Force all thrusters to neutral during stabilization
        // Prevents any residual thrust that could affect stability measurement
        for (uint8_t i=0; i <AP_MOTORS_MAX_NUM_MOTORS; i++) {
            if (motors.motor_is_enabled(i)) {
                motors.output_test_num(i, 1500);  // 1500µs = neutral PWM
            }
        }
        
        // Monitor vehicle angular motion using IMU gyroscope data
        // Calculate gyro magnitude squared for computational efficiency: |gyro|²
        Vector3f gyro = ahrs.get_gyro();
        float gyro_magnitude_squared = gyro * gyro;  // Dot product = magnitude²
        
        // Reset settling timer if vehicle is still moving above threshold
        // Threshold: 0.01 rad²/s² (equivalent to ~0.1 rad/s angular rate)
        if (gyro_magnitude_squared > 0.01f) {
            settling_timer = AP_HAL::millis();  // Restart 500ms countdown
        }
        
        // Check if minimum settling time (500ms) has elapsed
        // Only proceed to thrust testing after sustained stability
        if (AP_HAL::millis() > (settling_timer + 500)) {
            md_state = THRUSTING;                    // Begin thrust test phase
            thrusting_timer = AP_HAL::millis();      // Initialize thrust timing
        }

        break;

    /**
     * @brief THRUSTING State - Active motor test thrust application
     * 
     * @details Applies controlled thrust to the current motor for exactly 500ms
     *          to generate measurable angular response. The thrust magnitude is
     *          carefully calibrated to produce detectable motion without causing
     *          dangerous vehicle excursions.
     * 
     * @section thrust_parameters Thrust Parameters
     * - Duration: Exactly 500ms for consistent measurement conditions
     * - Magnitude: ±300 PWM units from neutral (1200-1800µs range)
     * - PWM calculation: 1500 + (300 × current_direction)
     *   - UP direction: 1800µs (maximum safe positive thrust)
     *   - DOWN direction: 1200µs (maximum safe negative thrust)
     * 
     * @section thrust_safety Safety Considerations
     * - Thrust magnitude limited to prevent dangerous vehicle motion
     * - Duration limited to minimize water displacement and wake effects
     * - Automatic abort if motor output command fails
     * - All other motors remain at neutral (1500µs) during test
     * 
     * @warning The 300 PWM unit thrust magnitude represents maximum safe test level.
     *          Higher values may cause excessive vehicle motion or loss of control.
     * 
     * @note Thrust duration of 500ms provides sufficient response time for gyroscope
     *       measurement while minimizing hydrodynamic disturbances in the test area.
     */
    case THRUSTING:
        // Continue thrust application for the full 500ms test duration
        if (AP_HAL::millis() < (thrusting_timer + 500)) {
            // Calculate test PWM: neutral (1500) + thrust magnitude (±300)
            int16_t test_pwm = 1500 + (300 * current_direction);
            
            // Apply test thrust to current motor only
            // Returns false if motor output fails (invalid motor index, ESC error, etc.)
            if (!motors.output_test_num(current_motor, test_pwm)) {
                // ABORT: Motor output failure indicates hardware problem
                // This could be due to invalid motor index, ESC failure, or power issues
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Motor %d output failed - aborting detection!", 
                               current_motor + 1);
                md_state = DONE;  // Exit motor detection mode immediately
            }

        } else {
            // Thrust duration complete - proceed to response analysis
            md_state = DETECTING;
        }
        break;

    /**
     * @brief DETECTING State - Motor response analysis and direction determination
     * 
     * @details Analyzes the vehicle's angular response to the test thrust and determines
     *          if the motor is correctly connected or needs direction reversal. This is
     *          the most critical phase of motor detection, requiring precise interpretation
     *          of gyroscope data in underwater conditions.
     * 
     * @section detection_algorithm Detection Algorithm
     * The algorithm compares measured angular response to expected motor angular factors:
     * 1. Read current gyroscope rates in body frame (roll, pitch, yaw)
     * 2. Apply thresholds to determine significant angular motion direction
     * 3. Compensate for test direction (UP/DOWN) to get normalized response
     * 4. Compare with configured motor angular factors from frame definition
     * 5. Determine if motor is correct, reversed, or has measurement error
     * 
     * @section threshold_values Angular Rate Thresholds
     * - Roll/Pitch axes: ±0.4 rad/s (≈23°/s) - typical for lateral thrusters
     * - Yaw axis: ±0.5 rad/s (≈29°/s) - higher threshold for vertical thrusters
     * - Thresholds account for underwater damping and hydrodynamic effects
     * 
     * @section underwater_considerations Underwater-Specific Factors
     * - Water damping reduces angular response compared to aerial vehicles
     * - Buoyancy effects may influence response magnitude and timing
     * - Thruster wake effects can create secondary motion components
     * - Shallow water or proximity to obstacles may affect response
     * 
     * @warning Threshold values are optimized for typical underwater conditions.
     *          Operation in unusual environments (very shallow water, confined spaces,
     *          extreme currents) may require threshold adjustment.
     * 
     * @note Motor angular factors are defined in the vehicle frame configuration
     *       and must be correctly set for accurate direction detection.
     */
    case DETECTING:
    {
        // Read current gyroscope angular rates in body frame (rad/s)
        Vector3f gyro = ahrs.get_gyro();
        
        /**
         * @brief Roll axis motion analysis (rotation about X-axis)
         * 
         * @details Detects significant roll motion from lateral thrusters.
         *          Positive gyro.x indicates right roll, negative indicates left roll.
         *          Threshold: ±0.4 rad/s (≈23°/s)
         */
        bool roll_positive = gyro.x > 0.4f;     // Right roll detected
        bool roll_negative = gyro.x < -0.4f;    // Left roll detected
        // Convert to normalized direction: +1 (right), -1 (left), or 0 (no significant motion)
        int roll_response = (int(roll_positive) - int(roll_negative)) * current_direction;

        /**
         * @brief Pitch axis motion analysis (rotation about Y-axis)
         * 
         * @details Detects significant pitch motion from fore/aft thrusters.
         *          Positive gyro.y indicates nose up, negative indicates nose down.
         *          Threshold: ±0.4 rad/s (≈23°/s)
         */
        bool pitch_positive = gyro.y > 0.4f;    // Nose up detected
        bool pitch_negative = gyro.y < -0.4f;   // Nose down detected  
        // Convert to normalized direction: +1 (up), -1 (down), or 0 (no significant motion)
        int pitch_response = (int(pitch_positive) - int(pitch_negative)) * current_direction;

        /**
         * @brief Yaw axis motion analysis (rotation about Z-axis)
         * 
         * @details Detects significant yaw motion from vertical/azimuth thrusters.
         *          Positive gyro.z indicates clockwise yaw (looking down), negative indicates CCW.
         *          Threshold: ±0.5 rad/s (≈29°/s) - higher due to vertical thruster characteristics
         */
        bool yaw_positive = gyro.z > 0.5f;      // Clockwise yaw detected
        bool yaw_negative = gyro.z < -0.5f;     // Counter-clockwise yaw detected
        // Convert to normalized direction: +1 (CW), -1 (CCW), or 0 (no significant motion)
        int yaw_response = (int(yaw_positive) - int(yaw_negative)) * current_direction;

        // Create response vector for comparison with expected motor angular factors
        Vector3f measured_response(roll_response, pitch_response, yaw_response);
        
        // Get expected angular factors for current motor from frame configuration
        Vector3f expected_factors = motors.get_motor_angular_factors(current_motor);
        
        /**
         * @brief Motor direction validation and correction
         * 
         * @details Compares measured response with expected angular factors to determine
         *          if the motor connection is correct, reversed, or has an error.
         */
        
        // Case 1: Motor response matches expected factors - motor is correctly connected
        if (measured_response == expected_factors) {
            gcs().send_text(MAV_SEVERITY_INFO, "Thruster %d direction correct - validation passed", 
                           current_motor + 1);
        }
        // Case 2: Motor response is inverted - motor is physically reversed
        else if (-measured_response == expected_factors) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Thruster %d direction reversed - correcting configuration", 
                           current_motor + 1);
            // Automatically correct the motor direction in configuration
            motors.set_reversed(current_motor, true);
        }
        // Case 3: No valid response detected - try alternate direction or report failure
        else {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Thruster %d: unclear response (measured: %.1f,%.1f,%.1f expected: %.1f,%.1f,%.1f)", 
                           current_motor + 1,
                           (double)measured_response.x, (double)measured_response.y, (double)measured_response.z,
                           (double)expected_factors.x, (double)expected_factors.y, (double)expected_factors.z);
            
            /**
             * @brief Alternate direction testing for unclear responses
             * 
             * @details If the initial direction test fails, try the opposite direction.
             *          This accounts for environmental factors or thruster mounting variations.
             *          Common causes of unclear responses:
             *          - Insufficient water depth (ground effect)
             *          - Proximity to obstacles (wall effect)  
             *          - Thruster blockage or damage
             *          - Incorrect frame configuration
             *          - ESC calibration issues
             */
            if (current_direction == DOWN) {
                // Both directions tested and failed - this indicates a serious problem
                gcs().send_text(MAV_SEVERITY_ERROR, 
                               "MOTOR DETECTION FAILED: Thruster %d shows no valid response in either direction", 
                               current_motor + 1);
                gcs().send_text(MAV_SEVERITY_ERROR, 
                               "Check: 1) Thruster connection 2) Frame setup 3) Water depth 4) Obstacles");
                md_state = DONE;  // Abort motor detection
                break;
            }
            
            // Try opposite direction (DOWN) before giving up
            current_direction = DOWN;
            md_state = SETTLING;  // Return to settling phase for opposite direction test
            break;
        }
        
        /**
         * @brief Advance to next motor or complete testing
         * 
         * @details Successful motor validation - proceed to test the next enabled motor
         *          or complete the detection sequence if all motors have been tested.
         */
        md_state = SETTLING;         // Return to settling for next motor
        current_motor++;             // Advance to next motor index
        current_direction = UP;      // Reset to positive direction for next motor
        
        // Check if we've tested all enabled motors
        if (!motors.motor_is_enabled(current_motor)) {
            md_state = DONE;  // All motors tested - complete detection sequence
            gcs().send_text(MAV_SEVERITY_NOTICE, 
                           "MOTOR DETECTION COMPLETE: All thruster directions validated");
        }
        break;
    }
    /**
     * @brief DONE State - Motor detection completion and safe mode transition
     * 
     * @details Final state of motor detection sequence, responsible for safely
     *          transitioning back to normal operation and ensuring all thruster
     *          outputs are properly configured for subsequent flight operations.
     * 
     * @section completion_actions Completion Actions
     * 1. Return to previous flight mode (stored in sub.prev_control_mode)
     * 2. Automatically disarm vehicle for safety and configuration verification
     * 3. Preserve all motor direction corrections made during detection
     * 4. Log completion status for post-test analysis
     * 
     * @section safety_procedures Safety Procedures
     * - Automatic disarming prevents accidental thruster activation
     * - Mode transition uses MISSION_END reason for proper logging
     * - All motor configuration changes are immediately saved to parameters
     * - Vehicle must be manually re-armed after verifying results
     * 
     * @warning After motor detection completion:
     *          1. Verify all reported motor corrections are acceptable
     *          2. Check parameter values were saved correctly  
     *          3. Test vehicle response in manual mode before autonomous operation
     *          4. Consider shallow water test flights before deep water operations
     * 
     * @note Motor direction corrections are automatically saved to non-volatile
     *       memory and will persist across power cycles and firmware updates.
     * 
     * @section post_test_verification Post-Test Verification Checklist
     * - Review GCS messages for any motor failures or warnings
     * - Verify expected number of motors were tested
     * - Check motor reversal flags match physical installation
     * - Perform controlled manual thrust test in safe environment
     * - Update vehicle documentation with any configuration changes
     */
    case DONE:
        // Log successful completion of motor detection sequence
        gcs().send_text(MAV_SEVERITY_NOTICE, 
                       "Motor detection sequence completed - returning to previous mode");
        
        // Return to the flight mode that was active before motor detection
        // This ensures operators can resume normal operations immediately
        set_mode(sub.prev_control_mode, ModeReason::MISSION_END);
        
        // Automatically disarm the vehicle for safety
        // This prevents accidental thruster activation and forces operator
        // to consciously re-arm after reviewing detection results
        sub.arming.disarm(AP_Arming::Method::MOTORDETECTDONE);
        
        break;
    }
}
