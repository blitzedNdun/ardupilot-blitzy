/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.

   This class inherits from AC_AttitudeControl_Multi and provides functionality
   specific to tailsitter quadplanes.
   
   **TAILSITTER ATTITUDE CONTROL OVERVIEW**
   
   Tailsitters are unique VTOL aircraft that transition between multirotor and fixed-wing
   flight by rotating the entire airframe. This creates complex control challenges:
   
   1) Coordinate frame transformations: The body frame orientation changes dramatically
      between hover (nose up) and forward flight (nose forward)
   
   2) Control authority transitions: Roll/yaw axes interchange effectiveness based on
      pitch angle proximity to vertical (±90°)
   
   3) Mixed control modes: Body-frame roll control for stability during transitions
   
   4) Selective controller relaxation for vectored thrust tailsitters during motor
      positioning phases
   
   **SAFETY CRITICAL CONSIDERATIONS**
   
   @warning Tailsitter control parameters must be carefully tuned for each airframe
   @warning Improper PID gains can cause oscillations or loss of control during transition
   @warning Roll-yaw mixing near vertical attitudes requires robust attitude estimation
   @warning Motor failure during transition phases may require immediate manual intervention
   
   **INTEGRATION WITH VTOL FLIGHT MODES**
   
   This controller integrates with the VTOL state machine to provide:
   - Smooth transitions between hover and forward flight attitudes
   - Coordinated control authority handover between multirotor and plane control surfaces
   - Emergency failsafe handling during transition phases
   - Compatibility with vectored thrust motor positioning systems
 */
#include "AC_AttitudeControl_TS.h"

/**
 * @brief Selectively relax attitude controllers for tailsitter-specific operations
 * 
 * @details This method implements selective attitude controller relaxation specifically
 *          designed for vectored thrust tailsitters (TVBS) during motor positioning phases.
 *          Unlike traditional multirotor relaxation, this allows independent control of
 *          individual attitude axes to support motor tilt operations while maintaining
 *          stability in other axes.
 * 
 * @param exclude_pitch If true, relax only roll and yaw controllers while maintaining
 *                      active pitch control for motor tilt operations
 * 
 * **SELECTIVE RELAXATION PROCESS:**
 * 
 * 1. **Pitch Axis Preservation**: When exclude_pitch=true, pitch control remains active
 *    to allow TVBS motors to tilt up during throttle_wait states without disturbing
 *    roll/yaw stability
 * 
 * 2. **Quaternion-Based Target Adjustment**: Current attitude is used as baseline,
 *    with pitch component zeroed through quaternion rotation to eliminate pitch error
 * 
 * 3. **Rate Target Synchronization**: Angular velocity targets are initialized to
 *    current gyroscope readings to prevent sudden rate jumps when relaxation ends
 * 
 * 4. **Integral Term Management**: Roll and yaw PID integrators are reset to prevent
 *    windup during relaxed operation, ensuring smooth controller re-engagement
 * 
 * **COORDINATE FRAME CONSIDERATIONS:**
 * 
 * The pitch rotation uses body-frame Y-axis (Vector3f(0, -1, 0)) which corresponds
 * to the vehicle's lateral axis. For tailsitters, this ensures proper pitch angle
 * adjustment regardless of current orientation.
 * 
 * @warning This method should only be called during controlled transition phases
 * @warning Improper use during active flight can cause attitude control degradation
 * @warning Roll and yaw integral windup protection is critical for stable re-engagement
 */
void AC_AttitudeControl_TS::relax_attitude_controllers(bool exclude_pitch)
{
    // **SELECTIVE ATTITUDE CONTROLLER RELAXATION**
    // If exclude_pitch: relax roll and yaw rate controller outputs only,
    // leaving pitch controller active to let TVBS motors tilt up while in throttle_wait
    if (exclude_pitch) {
        
        // **STEP 1: QUATERNION-BASED ATTITUDE RETRIEVAL**
        // Get the current attitude quaternion from AHRS for precise orientation reference
        // This provides the most accurate representation of current vehicle attitude
        Quaternion current_attitude;
        _ahrs.get_quat_body_to_ned(current_attitude);

        // Convert quaternion to Euler angles for pitch component extraction
        // Note: Euler angles are used here only for pitch isolation, not control
        Vector3f current_eulers;
        current_attitude.to_euler(current_eulers.x, current_eulers.y, current_eulers.z);

        // **STEP 2: PITCH-PRESERVING TARGET COMPUTATION**
        // Set target attitude to zero pitch with (approximate) current roll and yaw
        // by rotating the current_attitude quaternion by the error in desired pitch
        // This maintains current roll/yaw while eliminating pitch error component
        Quaternion pitch_rotation;
        pitch_rotation.from_axis_angle(Vector3f(0, -1, 0), current_eulers.y);  // Rotate about body Y-axis
        _attitude_target = current_attitude * pitch_rotation;
        _attitude_target.normalize();  // Ensure unit quaternion for stability
        
        // Update Euler target representation for logging and monitoring
        _attitude_target.to_euler(_euler_angle_target_rad.x, _euler_angle_target_rad.y, _euler_angle_target_rad.z);
        
        // **STEP 3: ATTITUDE ERROR CALCULATION**
        // Compute quaternion attitude error for subsequent control calculations
        // This error will be zero for pitch, non-zero for roll/yaw (which will be relaxed)
        _attitude_ang_error = current_attitude.inverse() * _attitude_target;

        // **STEP 4: ANGULAR VELOCITY TARGET SYNCHRONIZATION**
        // Initialize the roll and yaw angular rate variables to the current rate
        // This prevents sudden rate jumps when controllers re-engage after relaxation
        _ang_vel_target_rads = _ahrs.get_gyro();
        ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);
        
        // Set body-frame angular velocity targets to current gyroscope readings
        // X-axis: Roll rate synchronization
        // Z-axis: Yaw rate synchronization  
        // (Y-axis pitch rate remains under active control)
        _ang_vel_body_rads.x = _ahrs.get_gyro().x;
        _ang_vel_body_rads.z = _ahrs.get_gyro().z;

        // **STEP 5: INTEGRAL TERM MANAGEMENT**
        // Reset the roll and yaw I terms to prevent integral windup during relaxation
        // This ensures smooth controller re-engagement when relaxation ends
        // Pitch integral term is preserved for continued active control
        get_rate_roll_pid().reset_I();   // Clear roll integral accumulation
        get_rate_yaw_pid().reset_I();    // Clear yaw integral accumulation
        
    } else {
        // **FULL ATTITUDE CONTROLLER RELAXATION**
        // Use base class method for complete attitude controller relaxation
        // This path is used when all attitude axes should be relaxed simultaneously
        AC_AttitudeControl::relax_attitude_controllers();
    }
}

/**
 * @brief Commands tailsitter attitude using centidegree interface
 * 
 * @details Public interface wrapper that converts centidegree inputs to radians
 *          for internal processing. This provides a convenient interface for
 *          flight mode implementations that work in centidegree units.
 * 
 * @param plane_controls Enable plane-style control mixing near vertical attitudes
 * @param body_roll_cd Body-frame roll angle in centidegrees (-9000 to +9000)
 * @param euler_pitch_cd Euler pitch angle in centidegrees (-9000 to +9000)  
 * @param euler_yaw_rate_cds Yaw rate in centidegrees per second
 * 
 * @see input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad() for detailed algorithm documentation
 * 
 * **UNIT CONVERSIONS:**
 * - 1 degree = 100 centidegrees
 * - 90 degrees = 9000 centidegrees (typical pitch limit)
 * - Conversion uses built-in cd_to_rad() function for precision
 */
void AC_AttitudeControl_TS::input_euler_rate_yaw_euler_angle_pitch_bf_roll_cd(bool plane_controls, float body_roll_cd, float euler_pitch_cd, float euler_yaw_rate_cds)
{
    // **UNIT CONVERSION FROM CENTIDEGREES TO RADIANS**
    // Convert from centidegrees on public interface to radians for internal calculations
    // This maintains precision while providing convenient public interface units
    float euler_yaw_rate_rads = cd_to_rad(euler_yaw_rate_cds);  // Convert yaw rate: cds -> rad/s
    float euler_pitch_rad     = cd_to_rad(euler_pitch_cd);      // Convert pitch angle: cd -> rad
    float body_roll_rad       = cd_to_rad(body_roll_cd);        // Convert body roll: cd -> rad

    // Forward to radian-based implementation for actual attitude control processing
    input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(plane_controls, body_roll_rad, euler_pitch_rad, euler_yaw_rate_rads);
}

/**
 * @brief Core tailsitter attitude control algorithm with body-frame roll and plane-style mixing
 * 
 * @details This is the heart of tailsitter attitude control, implementing sophisticated
 *          coordinate frame transformations and control authority transitions based on
 *          vehicle orientation. The algorithm handles the complex interaction between
 *          multirotor-style body-frame roll control and plane-style control effectiveness
 *          as the vehicle transitions between hover and forward flight orientations.
 * 
 * @param plane_controls Enable plane-style control mixing when pitch approaches ±90°
 * @param body_roll_rad Body-frame roll angle in radians (about vehicle's longitudinal axis)
 * @param euler_pitch_rad Euler pitch angle in radians (constrained to ±90°)
 * @param euler_yaw_rate_rads Desired yaw rate in radians per second
 * 
 * **ALGORITHM OVERVIEW:**
 * 
 * 1. **Pitch Constraint Enforcement**: Pitch angle is hard-limited to ±90° to prevent
 *    gimbal lock and maintain valid control authority
 * 
 * 2. **Roll-Yaw Mixing Calculation**: Control effectiveness varies with pitch angle:
 *    - Near horizontal (pitch ≈ 0°): Roll primarily affects bank angle
 *    - Near vertical (pitch ≈ ±90°): Roll primarily affects heading
 * 
 * 3. **Plane Controls Logic**: When enabled, swaps roll/yaw effectiveness based on
 *    pitch angle to maintain intuitive control response during transitions
 * 
 * 4. **Quaternion Target Generation**: Builds attitude target through sequential
 *    rotations to avoid Euler angle singularities
 * 
 * 5. **Attitude Error Calculation**: Uses quaternion math for robust error computation
 *    even near vertical attitudes
 * 
 * **COORDINATE FRAME TRANSFORMATIONS:**
 * 
 * The algorithm operates in multiple coordinate frames:
 * - **Body Frame**: Vehicle's natural coordinate system (X forward, Y right, Z down)
 * - **Euler Frame**: Traditional aerospace angles (roll, pitch, yaw)
 * - **NED Frame**: North-East-Down navigation reference frame
 * 
 * For tailsitters, body-frame roll control provides stability during transitions
 * because it acts about the vehicle's natural stability axis regardless of orientation.
 * 
 * **CONTROL AUTHORITY TRANSITIONS:**
 * 
 * The plane_controls flag enables smooth control authority handover:
 * - When pitch ≈ 0° (forward flight): Traditional airplane-style control
 * - When pitch ≈ 90° (hover): Multirotor-style control  
 * - During transition: Blended control based on sin/cos of pitch angle
 * 
 * @warning Attitude estimation must be robust near vertical attitudes (±90° pitch)
 * @warning Large attitude errors can cause control authority saturation
 * @warning Quaternion normalization is critical for numerical stability
 */
void AC_AttitudeControl_TS::input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(bool plane_controls, float body_roll_rad, float euler_pitch_rad, float euler_yaw_rate_rads)
{
    // **STEP 1: PITCH CONSTRAINT ENFORCEMENT AND COORDINATE FRAME SETUP**
    
    // Enforce pitch angle limits to prevent gimbal lock and maintain valid control authority
    // Tailsitters operate effectively between -90° and +90° pitch angles
    // Hard limiting prevents numerical issues and maintains deterministic behavior
    euler_pitch_rad = constrain_float(euler_pitch_rad, -radians(90.0), radians(90.0));
    
    // Invert body roll sign for tailsitter coordinate frame convention
    // This aligns with the vehicle's natural stability characteristics
    // where positive roll input should bank the vehicle in the expected direction
    body_roll_rad = -body_roll_rad;

    // **PRE-COMPUTE TRIGONOMETRIC VALUES FOR ROLL-YAW MIXING**
    // These values determine control authority distribution between roll and yaw axes
    const float cpitch = cosf(euler_pitch_rad);        // Cosine of pitch: max at horizontal (1.0), min at vertical (0.0)
    const float spitch = fabsf(sinf(euler_pitch_rad)); // Absolute sine of pitch: min at horizontal (0.0), max at vertical (1.0)
    
    // **CONTROL AUTHORITY DISTRIBUTION EXPLANATION:**
    // - cpitch (cosine): Represents "plane-like" control effectiveness
    //   * High when horizontal (pitch ≈ 0°): Traditional airplane control authority
    //   * Low when vertical (pitch ≈ ±90°): Minimal airplane control authority
    // 
    // - spitch (sine): Represents "multirotor-like" control effectiveness  
    //   * Low when horizontal (pitch ≈ 0°): Minimal multirotor roll authority
    //   * High when vertical (pitch ≈ ±90°): Maximum multirotor roll authority

    // **STEP 2: QUATERNION-BASED ATTITUDE ERROR CALCULATION**
    
    // Retrieve current vehicle attitude as quaternion from AHRS
    // Quaternions provide singularity-free attitude representation crucial for tailsitters
    // which frequently operate near vertical attitudes where Euler angles become problematic
    Quaternion attitude_body;
    Quaternion error_quat;
    _ahrs.get_quat_body_to_ned(attitude_body);
    
    // Compute quaternion attitude error using inverse transformation
    // error_quat represents the rotation needed to align current attitude with target
    // This calculation remains valid even at vertical attitudes (±90° pitch)
    error_quat = attitude_body.inverse() * _attitude_target;
    
    // Convert quaternion error to axis-angle representation for control calculations
    // The axis-angle form provides intuitive error components (roll, pitch, yaw errors)
    // while preserving the mathematical robustness of quaternion operations
    Vector3f att_error;
    error_quat.to_axis_angle(att_error);
    
    // **ATTITUDE ERROR COMPONENTS:**
    // att_error.x: Roll error (rotation about X-axis)
    // att_error.y: Pitch error (rotation about Y-axis)  
    // att_error.z: Yaw error (rotation about Z-axis)
    // Magnitude represents total angular error, direction indicates correction axis

    // **STEP 3: ROLL-YAW MIXING CALCULATION AND CONTROL AUTHORITY TRANSITIONS**
    
    // Initialize yaw rate with direct input value
    float yaw_rate_rads = euler_yaw_rate_rads;
    
    // **PLANE CONTROLS LOGIC: CONTROL AUTHORITY TRANSITIONS**
    if (plane_controls) {
        // Implement dynamic roll-yaw mixing based on pitch angle proximity to vertical
        // This algorithm smoothly transitions control authority as tailsitter orientation changes
        
        // **MATHEMATICAL FOUNDATION:**
        // When pitch ≈ 0° (horizontal): cpitch ≈ 1, spitch ≈ 0
        //   - Yaw rate primarily from euler_yaw_rate_rads (traditional airplane yaw)
        //   - Body roll contributes to yaw rate (airplane banking for turns)
        //
        // When pitch ≈ ±90° (vertical): cpitch ≈ 0, spitch ≈ 1  
        //   - Yaw rate primarily from euler_yaw_rate_rads (multirotor yaw)
        //   - Body roll has minimal effect on yaw (multirotor-style control)
        
        yaw_rate_rads = (euler_yaw_rate_rads * spitch) + (body_roll_rad * cpitch);
        
        // **CONTROL AUTHORITY EXPLANATION:**
        // First term (euler_yaw_rate_rads * spitch): 
        //   - Direct yaw rate command scaled by vertical component
        //   - Maintains yaw authority when hovering (spitch ≈ 1)
        //
        // Second term (body_roll_rad * cpitch):
        //   - Roll-induced yaw for coordinated turns in forward flight  
        //   - Provides airplane-style banking turns when horizontal (cpitch ≈ 1)
        //   - Automatically reduces when vertical to prevent unwanted yaw coupling
    }
    
    // **STEP 4: YAW ERROR LIMITING AND WRAP-AROUND HANDLING**
    
    // Calculate current yaw error magnitude for stability analysis
    float yaw_error = fabsf(att_error.z);
    float error_ratio = yaw_error / M_PI_2;  // Normalize to 90-degree reference
    
    // **LARGE ATTITUDE ERROR PROTECTION:**
    // When yaw errors exceed 90°, reduce yaw rate commands to prevent:
    // 1. Control saturation and oscillation
    // 2. Rapid attitude changes that could destabilize the vehicle  
    // 3. Excessive control authority during large attitude corrections
    if (error_ratio > 1) {
        // Quadratic reduction provides smooth authority scaling:
        // - Small over-errors (error_ratio ≈ 1.1): Gentle reduction
        // - Large over-errors (error_ratio ≈ 2.0): Significant reduction  
        yaw_rate_rads /= (error_ratio * error_ratio);
        
        // **SAFETY RATIONALE:**
        // Large yaw errors often indicate:
        // - GPS heading initialization issues
        // - Compass calibration problems  
        // - Excessive manual attitude disturbances
        // Reducing command authority prevents aggressive corrections that could
        // cause loss of control or structural stress
    }
    
    // **STEP 5: YAW TARGET INTEGRATION WITH WRAP-AROUND HANDLING**
    
    // Integrate yaw rate to update yaw angle target with proper wrap-around
    // wrap_PI ensures yaw target stays within [-π, +π] range to prevent:
    // 1. Numerical overflow in long-duration flights
    // 2. Ambiguous heading targets (e.g., 370° vs 10°)
    // 3. Inefficient rotation directions for large heading changes
    _euler_angle_target_rad.z = wrap_PI(_euler_angle_target_rad.z + yaw_rate_rads * _dt_s);

    // **STEP 6: QUATERNION ATTITUDE TARGET COMPUTATION**
    
    // **COORDINATE FRAME TRANSFORMATIONS FOR TAILSITTER ORIENTATION**
    
    // Initialize base attitude target using Euler angles with zero roll
    // This establishes the primary orientation (pitch and yaw) in NED frame
    // before applying body-frame corrections for tailsitter-specific control
    _attitude_target.from_euler(0, euler_pitch_rad, _euler_angle_target_rad.z);
    
    // **BODY-FRAME TRANSFORMATIONS SPECIFIC TO TAILSITTER GEOMETRY:**
    // The following rotations account for the unique characteristics of tailsitter
    // control where body-frame roll acts differently based on vehicle orientation
    
    // **BODY-FRAME ROLL QUATERNION (Z-AXIS ROTATION):**
    // Apply body-frame roll scaled by |sin(pitch angle)| 
    // This scaling ensures roll control authority varies appropriately:
    // - When horizontal (spitch ≈ 0): Minimal body-roll effect on attitude target
    // - When vertical (spitch ≈ 1): Full body-roll authority for stability control
    Quaternion bf_roll_Q;
    bf_roll_Q.from_axis_angle(Vector3f(0, 0, spitch * body_roll_rad));
    
    // **MATHEMATICAL EXPLANATION:**
    // Z-axis rotation (Vector3f(0, 0, spitch * body_roll_rad)) represents rotation
    // about the vehicle's vertical axis (body Z). The spitch scaling factor ensures:
    // 1. Proper control authority distribution based on vehicle orientation
    // 2. Smooth transitions between hover and forward flight control modes
    // 3. Maintained stability during attitude transitions
    
    // **BODY-FRAME YAW QUATERNION (X-AXIS ROTATION):**  
    // Apply pitch-dependent rotation about body X-axis with different behavior
    // based on plane_controls setting for optimal control authority
    Quaternion bf_yaw_Q;
    if (plane_controls) {
        // **PLANE CONTROLS MODE:**
        // Rotate about X-axis by yaw rate scaled by cos(pitch)
        // This provides airplane-style control coupling where:
        // - Forward flight (cpitch ≈ 1): Full yaw rate authority about X-axis
        // - Vertical flight (cpitch ≈ 0): Minimal X-axis coupling
        bf_yaw_Q.from_axis_angle(Vector3f(cpitch, 0, 0), euler_yaw_rate_rads);
        
        // **COORDINATE FRAME RATIONALE:**
        // X-axis rotation affects pitch/yaw coupling similar to airplane elevators
        // Scaling by cpitch maintains appropriate authority during transitions
        
    } else {
        // **MULTIROTOR CONTROLS MODE:**
        // Apply body-roll induced pitch moment scaled by cos(pitch)
        // This accounts for cross-coupling effects in multirotor control mode
        bf_yaw_Q.from_axis_angle(Vector3f(-cpitch * body_roll_rad, 0, 0));
        
        // **CROSS-COUPLING EXPLANATION:**
        // Negative sign accounts for tailsitter coordinate frame conventions
        // cpitch scaling reduces cross-coupling when vertical (natural multirotor mode)
        // Full coupling when horizontal helps maintain coordinated flight
    }
    
    // **STEP 7: COMPOSITE ATTITUDE TARGET GENERATION**
    
    // Combine all rotations to form final attitude target
    // Order of operations: Base Euler attitude → Body roll → Body yaw  
    // This sequence ensures proper coordinate frame transformations
    _attitude_target = _attitude_target * bf_roll_Q * bf_yaw_Q;
    
    // **QUATERNION MULTIPLICATION ORDER SIGNIFICANCE:**
    // Right-multiplication applies rotations in body frame relative to current attitude
    // This maintains consistent behavior regardless of vehicle orientation and prevents
    // gimbal lock issues that would occur with pure Euler angle control

    // **STEP 8: EULER ANGLE TARGET LOGGING CONSIDERATIONS**
    
    // **CRITICAL LIMITATION: EULER ANGLE INDETERMINACY NEAR VERTICAL ATTITUDES**
    // _euler_angle_target_rad roll and pitch: Note: roll/yaw will be indeterminate when pitch is near ±90°
    // These should be used only for logging target Eulers, with the caveat noted above.
    // Also note that _attitude_target.from_euler() should only be used in special circumstances
    // such as when attitude is specified directly in terms of Euler angles.
    //
    // **COMMENTED OUT FOR SAFETY:**
    // _euler_angle_target_rad.x = _attitude_target.get_euler_roll();
    // _euler_angle_target_rad.y = euler_pitch_rad;
    //
    // **MATHEMATICAL REASONING:**
    // Near ±90° pitch (gimbal lock), roll and yaw become mathematically indeterminate
    // because multiple Euler angle combinations can represent the same physical orientation.
    // The quaternion representation (_attitude_target) remains valid and unambiguous.
    // 
    // **SAFETY IMPLICATION:** 
    // Using Euler angles for control near vertical would cause:
    // 1. Numerical instability and oscillations
    // 2. Unpredictable control responses  
    // 3. Potential loss of attitude control authority
    // The quaternion-based control remains stable throughout all orientations.

    // **STEP 9: RATE FEEDFORWARD INITIALIZATION**
    
    // Set rate feedforward requests to zero for clean attitude-only control
    // This ensures the attitude controller computes angular velocities purely from
    // attitude error rather than mixing with rate feedforward commands
    _euler_rate_target_rads.zero();   // Clear Euler rate targets (roll, pitch, yaw rates)
    _ang_vel_target_rads.zero();      // Clear angular velocity targets (body frame)
    
    // **CONTROL ARCHITECTURE RATIONALE:**
    // Zeroing feedforward terms provides:
    // 1. Predictable attitude control behavior 
    // 2. Clean separation between attitude and rate control loops
    // 3. Simplified tuning and analysis of attitude response
    // 4. Consistent behavior across different flight modes

    // **STEP 10: FINAL ATTITUDE ERROR CALCULATION**
    
    // Recompute attitude error quaternion with final attitude target
    // This accounts for all coordinate frame transformations and body-frame corrections
    error_quat = attitude_body.inverse() * _attitude_target;
    error_quat.to_axis_angle(att_error);
    
    // **QUATERNION ERROR SIGNIFICANCE:**
    // The final att_error vector represents the axis-angle rotation needed to 
    // align the current vehicle attitude with the computed target attitude.
    // This error drives the subsequent angular velocity generation.

    // **STEP 11: ANGULAR VELOCITY TARGET GENERATION**
    
    // Compute the angular velocity target from the attitude error using base class method
    // This converts the attitude error into body-frame angular velocity commands
    // that drive the rate control loops to achieve the desired attitude
    _ang_vel_body_rads = update_ang_vel_target_from_att_error(att_error);
    
    // **CONTROL LOOP INTEGRATION:**
    // The generated angular velocity targets (_ang_vel_body_rads) feed into the 
    // rate control PIDs which command motor outputs to achieve the desired rates.
    // This completes the attitude control chain:
    // Attitude Error → Angular Velocity Target → Rate Control → Motor Commands
    
    // **PERFORMANCE CHARACTERISTICS:**
    // - Attitude error computation: O(1) quaternion operations
    // - Angular velocity generation: Proportional control with optional derivatives
    // - Real-time execution suitable for 400Hz+ control loops
    // - Numerical stability maintained across all vehicle orientations
}
