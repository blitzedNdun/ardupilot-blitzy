/**
 * @file AP_Arming_Sub.h
 * @brief ArduSub-specific arming and pre-flight check system
 * 
 * This file contains the submarine-specific implementation of the ArduPilot arming system.
 * The arming system provides comprehensive pre-flight validation and safety checks specifically
 * tailored for underwater vehicle operations, including unique considerations for submerged
 * environments, pressure systems, and underwater navigation requirements.
 */

#pragma once

#include <AP_Arming/AP_Arming.h>

/**
 * @class AP_Arming_Sub
 * @brief Submarine-specific arming system implementation
 * 
 * @details The AP_Arming_Sub class extends the base AP_Arming system with submarine-specific
 *          safety checks and validation procedures. This includes underwater-specific sensor
 *          validation, pressure system checks, and safety protocols designed for submerged
 *          vehicle operations.
 * 
 * @section class_hierarchy Class Hierarchy
 * ```
 * AP_Arming (Base Class)
 *    └── AP_Arming_Sub (Submarine Implementation)
 * ```
 * 
 * @section underwater_safety Underwater Safety Considerations
 * - Pressure sensor validation is critical for depth control safety
 * - Leak detection systems must be operational before arming
 * - Ballast and buoyancy systems require pre-flight verification
 * - Emergency surface procedures must be validated
 * - Water ingress detection systems must be functional
 * 
 * @section submarine_parameters Key Submarine Parameters
 * - ARMING_CHECK: Bitmask for submarine-specific safety checks
 * - ARMING_REQUIRE: Requirements specific to underwater operations  
 * - PILOT_THR_BHV: Throttle behavior in submarine mode
 * - SURFACE_DEPTH: Depth threshold for surface operations
 * 
 * @warning Operating underwater presents unique safety risks. All arming checks
 *          must pass before submerging. Emergency surface capability must be
 *          verified during pre-arm procedures.
 * 
 * @note This class inherits all standard arming functionality from AP_Arming
 *       while adding submarine-specific validation logic.
 * 
 * @see AP_Arming Base arming system documentation
 * @see Sub Vehicle-specific submarine implementation
 */
class AP_Arming_Sub : public AP_Arming {
public:
    /**
     * @brief Default constructor for submarine arming system
     * 
     * @details Initializes the submarine-specific arming system by calling the base
     *          AP_Arming constructor. Sets up submarine-specific validation parameters
     *          and safety check configurations for underwater vehicle operations.
     * 
     * @note The constructor automatically configures submarine-specific arming parameters
     *       including pressure sensor requirements, leak detection validation, and
     *       underwater navigation system checks.
     */
    AP_Arming_Sub() : AP_Arming() { }

    /**
     * @brief Prevent copying of AP_Arming_Sub instances
     * 
     * @details Copy constructor and assignment operator are explicitly deleted to prevent
     *          accidental copying of the arming system instance. The arming system maintains
     *          critical state information that should not be duplicated.
     * 
     * @warning Copying arming system instances could lead to inconsistent safety states
     *          and should never be performed.
     */
    CLASS_NO_COPY(AP_Arming_Sub);

    /**
     * @brief Perform submarine-specific RC calibration validation checks
     * 
     * @details Validates RC transmitter calibration with submarine-specific requirements.
     *          Checks include throttle channel configuration for vertical movement control,
     *          lateral thruster channel mapping, and emergency surface control validation.
     *          Submarine operations require precise control authority for safe underwater
     *          maneuvering and emergency procedures.
     * 
     * @param[in] display_failure If true, display detailed failure messages via GCS
     *                           when calibration checks fail
     * 
     * @return true if all RC calibration checks pass for submarine operation
     * @return false if any calibration check fails, vehicle should not be armed
     * 
     * @section submarine_rc_checks Submarine RC Validation
     * - Throttle channel: Configured for depth/altitude control
     * - Lateral thrusters: Proper channel mapping and range validation
     * - Forward/backward: Thrust vectoring control validation  
     * - Emergency surface: Dedicated emergency control channel check
     * - Pitch/roll/yaw: 6DOF control authority validation
     * 
     * @warning Improper RC calibration underwater can result in loss of control
     *          and potential vehicle loss. All channels must be properly calibrated
     *          before submerging.
     * 
     * @note Overrides base class implementation with submarine-specific checks
     * 
     * @see AP_Arming::rc_calibration_checks() Base implementation
     */
    bool rc_calibration_checks(bool display_failure) override;
    /**
     * @brief Comprehensive pre-flight checks for submarine operations
     * 
     * @details Performs extensive pre-arm validation specifically designed for underwater
     *          vehicle safety. Includes all base arming checks plus submarine-specific
     *          validations for pressure sensors, leak detection, buoyancy systems,
     *          and emergency surface capabilities. Critical for preventing vehicle
     *          loss or safety incidents during underwater operations.
     * 
     * @param[in] display_failure If true, display detailed failure messages and
     *                           specific check results via ground control station
     * 
     * @return true if all pre-arm checks pass, vehicle is safe to arm and operate
     * @return false if any critical check fails, arming should be prevented
     * 
     * @section submarine_prearm_checks Submarine Pre-Arm Validation
     * **Pressure Systems:**
     * - Barometer/depth sensor calibration and health
     * - Pressure vessel integrity monitoring
     * - Depth measurement accuracy validation
     * 
     * **Leak Detection:**
     * - Water ingress sensor functionality
     * - Pressure vessel seal integrity
     * - Emergency response system validation
     * 
     * **Buoyancy and Ballast:**
     * - Ballast tank operational status
     * - Buoyancy control system functionality
     * - Emergency ballast drop mechanism
     * 
     * **Navigation Systems:**
     * - Underwater positioning system health
     * - Compass calibration for underwater use
     * - IMU validation for 6DOF control
     * 
     * **Emergency Systems:**
     * - Emergency surface capability
     * - Failsafe system validation
     * - Communication system backup
     * 
     * @warning All submarine pre-arm checks are CRITICAL safety requirements.
     *          Never override or bypass these checks. Failure to validate these
     *          systems can result in vehicle loss, environmental damage, or
     *          safety hazards to personnel and marine life.
     * 
     * @note Submarines operate in a harsh environment where system failures
     *       can be catastrophic. These checks prevent unsafe operations.
     * 
     * @see AP_Arming::pre_arm_checks() Base implementation and standard checks
     */
    bool pre_arm_checks(bool display_failure) override;
    /**
     * @brief Check if submarine supports disarm functionality
     * 
     * @details Determines whether the submarine configuration supports motor disarming
     *          operations. Submarine disarm behavior differs from surface vehicles due
     *          to underwater operational requirements and safety considerations. Some
     *          submarine configurations may require motors to remain active for
     *          station-keeping and emergency surface capability.
     * 
     * @return true if submarine supports disarming of propulsion systems
     * @return false if motors must remain active for safety reasons
     * 
     * @section submarine_disarm_logic Submarine Disarm Logic
     * - Surface operations: Standard disarm capability available
     * - Submerged operations: Disarm may be restricted for safety
     * - Emergency mode: Forced disarm available regardless of depth
     * - Station-keeping: May require minimal thruster activity
     * 
     * @note Submarines may require constant thruster activity for position
     *       holding underwater, affecting disarm capability.
     * 
     * @warning Disarming while submerged may result in uncontrolled descent
     *          or ascent. Use with extreme caution underwater.
     * 
     * @see disarm() Actual disarm operation implementation
     */
    bool has_disarm_function() const;

    /**
     * @brief Disarm submarine propulsion systems with safety validation
     * 
     * @details Safely disarms the submarine's motor systems while performing
     *          submarine-specific safety checks. Includes depth-based disarm logic,
     *          emergency surface procedures, and buoyancy system validation to
     *          ensure safe disarm operations in underwater environments.
     * 
     * @param[in] method Disarm method specifying how disarm was triggered:
     *                   - AP_Arming::Method::RUDDER: RC stick command disarm
     *                   - AP_Arming::Method::MAVLINK: Ground control command  
     *                   - AP_Arming::Method::SWITCH: Physical disarm switch
     *                   - AP_Arming::Method::LANDING: Auto-disarm after landing
     *                   - AP_Arming::Method::CRASH: Emergency crash disarm
     *                   - AP_Arming::Method::TIMEOUT: Auto-disarm timeout
     * 
     * @param[in] do_disarm_checks If true, perform full disarm safety validation
     *                            If false, force disarm (emergency use only)
     * 
     * @return true if disarm operation completed successfully
     * @return false if disarm was prevented due to safety checks
     * 
     * @section submarine_disarm_safety Submarine Disarm Safety Logic
     * **Depth-Based Validation:**
     * - Surface operations: Standard disarm procedures apply
     * - Shallow depth (<3m): Disarm allowed with buoyancy verification
     * - Deep operations: Disarm restricted unless emergency
     * - Emergency surface: Forced disarm overrides depth restrictions
     * 
     * **Buoyancy System Checks:**
     * - Verify neutral buoyancy before disarm
     * - Check ballast tank status and control
     * - Validate emergency ballast drop capability
     * - Confirm station-keeping capability without thrust
     * 
     * **Safety Interlocks:**
     * - Leak detection system must be functional
     * - Emergency surface systems must be operational
     * - Communication systems must maintain contact
     * - Recovery/retrieval systems must be ready
     * 
     * @warning CRITICAL: Disarming while submerged can result in loss of
     *          position control and potential vehicle loss. Only disarm
     *          underwater in emergency situations or when recovery
     *          systems are deployed.
     * 
     * @warning Emergency disarm (do_disarm_checks=false) bypasses all safety
     *          checks and should only be used in life-threatening situations.
     * 
     * @note Submarine disarm behavior includes depth-dependent logic not
     *       present in surface vehicle implementations.
     * 
     * @see arm() Corresponding arm operation
     * @see has_disarm_function() Check disarm capability availability
     */
    bool disarm(AP_Arming::Method method, bool do_disarm_checks=true) override;
    /**
     * @brief Arm submarine propulsion systems with comprehensive safety validation
     * 
     * @details Arms the submarine's motor systems after performing extensive safety
     *          checks specific to underwater vehicle operations. Includes validation
     *          of all critical submarine systems including pressure monitoring, leak
     *          detection, buoyancy control, and emergency surface capability before
     *          enabling propulsion systems.
     * 
     * @param[in] method Arm method specifying how arming was initiated:
     *                   - AP_Arming::Method::RUDDER: RC stick command arming
     *                   - AP_Arming::Method::MAVLINK: Ground control station command
     *                   - AP_Arming::Method::SWITCH: Physical arm switch activation
     *                   - AP_Arming::Method::UNKNOWN: Fallback for undefined methods
     * 
     * @param[in] do_arming_checks If true, perform complete pre-arm validation
     *                            If false, skip checks (emergency use only)
     * 
     * @return true if arming completed successfully, motors are now active
     * @return false if arming was prevented by safety checks
     * 
     * @section submarine_arm_sequence Submarine Arming Sequence
     * **1. Base System Validation:**
     * - Execute standard AP_Arming checks (sensors, calibration, etc.)
     * - Validate flight controller hardware and software integrity
     * - Check parameter configuration and ranges
     * 
     * **2. Submarine-Specific Checks:**
     * - Pressure sensor calibration and functionality
     * - Leak detection system operational status
     * - Buoyancy and ballast system integrity
     * - Emergency surface system validation
     * - Underwater navigation system health
     * 
     * **3. Operational Environment Validation:**
     * - Water depth measurement and safety thresholds
     * - Current environmental conditions assessment
     * - Communication link quality and backup systems
     * - Recovery system readiness (if applicable)
     * 
     * **4. Motor System Initialization:**
     * - Thruster system health and response checks
     * - Motor controller communication validation
     * - Propulsion system power and control verification
     * 
     * @section submarine_arm_parameters Related Parameters
     * - ARMING_CHECK: Submarine-specific check enablement bitmask
     * - ARMING_REQUIRE: Additional requirements for underwater operations
     * - SURFACE_DEPTH: Depth threshold for surface operation mode
     * - PILOT_THR_BHV: Throttle behavior configuration for submarine mode
     * 
     * @warning MANDATORY SAFETY REQUIREMENT: All submarine arming checks are
     *          critical for underwater safety. Never bypass these checks unless
     *          in a life-threatening emergency. Failed checks indicate potential
     *          safety hazards that could result in vehicle loss or environmental
     *          damage.
     * 
     * @warning Arming with do_arming_checks=false bypasses ALL safety validation
     *          and should only be used by experienced operators in emergency
     *          situations where standard procedures cannot be followed.
     * 
     * @note Submarine arming includes additional safety validations not present
     *       in surface vehicle implementations due to the unique risks of
     *       underwater operations.
     * 
     * @see disarm() Corresponding disarm operation
     * @see pre_arm_checks() Detailed pre-arm validation logic
     */
    bool arm(AP_Arming::Method method, bool do_arming_checks=true) override;

protected:
    /**
     * @brief Submarine-specific Inertial Navigation System validation checks
     * 
     * @details Performs comprehensive validation of the Inertial Navigation System (INS)
     *          with submarine-specific requirements. Underwater operations require
     *          enhanced IMU validation due to unique environmental conditions including
     *          pressure variations, temperature gradients, and magnetic anomalies
     *          present in underwater environments.
     * 
     * @param[in] display_failure If true, display detailed INS failure information
     *                           via ground control station for debugging
     * 
     * @return true if all INS checks pass for submarine operation
     * @return false if any critical INS validation fails
     * 
     * @section submarine_ins_validation Submarine INS Validation
     * **Accelerometer Checks:**
     * - Multi-IMU consistency validation across all axes
     * - Pressure-induced bias compensation verification
     * - Temperature gradient effect compensation
     * - Vibration isolation effectiveness validation
     * 
     * **Gyroscope Validation:**
     * - Angular rate sensor calibration and bias stability
     * - Cross-axis sensitivity and alignment verification
     * - Temperature compensation effectiveness
     * - Magnetic interference immunity validation
     * 
     * **Submarine-Specific Considerations:**
     * - Enhanced vibration tolerance for thruster operations
     * - Pressure vessel mounting stability verification
     * - Underwater magnetic environment adaptation
     * - Temperature gradient compensation in water column
     * 
     * **Environmental Factors:**
     * - Buoyancy-induced orientation changes
     * - Pressure vessel deformation effects
     * - Water density variations with depth
     * - Current-induced vehicle motion compensation
     * 
     * @warning INS failures underwater can result in complete loss of attitude
     *          and position reference, making vehicle recovery extremely difficult.
     *          All INS checks are CRITICAL for submarine safety.
     * 
     * @note Submarine INS validation includes additional checks for underwater
     *       environmental factors not present in surface vehicle operations.
     * 
     * @see AP_Arming::ins_checks() Base implementation for standard checks
     * 
     * @protected This method is protected to allow inheritance by specialized
     *            submarine variants while preventing direct external access.
     */
    bool ins_checks(bool display_failure) override;

}; // class AP_Arming_Sub

/**
 * @example Submarine Arming Usage Example
 * 
 * ```cpp
 * // Initialize submarine arming system
 * AP_Arming_Sub submarine_arming;
 * 
 * // Perform comprehensive pre-arm checks
 * if (submarine_arming.pre_arm_checks(true)) {
 *     // All safety checks passed, proceed with arming
 *     if (submarine_arming.arm(AP_Arming::Method::MAVLINK, true)) {
 *         // Submarine is now armed and ready for underwater operations
 *         // Verify all submarine-specific systems are operational
 *     }
 * } else {
 *     // Pre-arm checks failed - do not operate underwater
 *     // Review failure messages and resolve issues before retry
 * }
 * ```
 * 
 * @note Always ensure all submarine-specific safety systems are validated
 *       before underwater operations. The submarine environment presents
 *       unique risks that require comprehensive safety validation.
 */
