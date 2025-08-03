/**
 * @file doxygen_template.h
 * @brief Doxygen comment template and examples for ArduPilot development
 * 
 * This header file provides comprehensive examples and templates for documenting
 * ArduPilot code using Doxygen-style comments. It demonstrates best practices
 * for API documentation, safety-critical code annotation, and parameter
 * documentation following ArduPilot conventions.
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2009-2024 ArduPilot contributors. All rights reserved.
 * @license GPL-3.0-or-later
 * 
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

// This is a documentation template file - not for compilation
#ifndef DOXYGEN_TEMPLATE_DOCUMENTATION_ONLY

/**
 * @brief Example enumeration documentation
 * 
 * @details This enumeration demonstrates proper documentation of enum values
 *          with clear descriptions and usage contexts.
 */
enum class FlightMode : uint8_t {
    STABILIZE = 0,    ///< Manual flight with attitude stabilization
    ACRO = 1,         ///< Rate control mode for aerobatic flight  
    ALT_HOLD = 2,     ///< Altitude hold with manual roll/pitch control
    AUTO = 3,         ///< Autonomous waypoint navigation mode
    GUIDED = 4,       ///< Guided mode accepting external position commands
    LOITER = 5,       ///< Position hold mode with manual stick control
    RTL = 6,          ///< Return to launch autonomous mode
    LAND = 9          ///< Autonomous landing mode
};

/**
 * @brief Example macro documentation
 * 
 * @details Demonstrates how to document preprocessor macros with parameters
 *          and usage examples.
 * 
 * @param rate_hz Update rate in hertz for the control loop
 * @param dt_s Delta time in seconds between updates
 * 
 * Example usage:
 * @code
 * CONTROL_LOOP_TIMING(400, 0.0025f);
 * @endcode
 */
#define CONTROL_LOOP_TIMING(rate_hz, dt_s) \
    static_assert((rate_hz) * (dt_s) == 1.0f, "Rate and delta time must be consistent")

/**
 * @brief Example class documentation with comprehensive member documentation
 * 
 * @details This class demonstrates proper Doxygen documentation for ArduPilot
 *          classes, including constructor documentation, member variables,
 *          and method documentation with safety annotations.
 * 
 * The class implements core flight control algorithms with real-time
 * constraints and safety-critical functionality. All public methods
 * must maintain deterministic execution times for flight safety.
 * 
 * @note This class requires initialization before use via init() method
 * @warning Improper configuration can result in vehicle instability
 */
class FlightController {
public:
    /**
     * @brief Constructor initializes flight controller with default parameters
     * 
     * @details Sets up initial state with safe default values. All control
     *          gains are initialized to zero until proper configuration is
     *          loaded from parameter storage.
     * 
     * @note Vehicle will not arm until parameters are properly configured
     */
    FlightController();

    /**
     * @brief Calculate desired attitude from pilot input and current state
     * 
     * @details This function implements rate-controlled stabilize mode,
     *          converting pilot stick inputs to desired attitude quaternions
     *          while respecting configured limits and expo curves.
     * 
     * @param[in]  pilot_roll_cd   Pilot roll input in centidegrees (-4500 to 4500)
     * @param[in]  pilot_pitch_cd  Pilot pitch input in centidegrees (-4500 to 4500)
     * @param[in]  pilot_yaw_rate  Pilot yaw rate in deg/s
     * @param[out] target_attitude Desired vehicle attitude quaternion
     * 
     * @return true if calculation successful, false if limits exceeded
     * 
     * @note This is called at main loop rate (typically 400Hz)
     * @warning Modifying rate limits can affect vehicle stability
     */
    bool calculate_attitude_target(int16_t pilot_roll_cd, int16_t pilot_pitch_cd, 
                                  float pilot_yaw_rate, Quaternion &target_attitude);

    /**
     * @brief Initialize flight controller with vehicle-specific parameters
     * 
     * @details Performs comprehensive initialization of all subsystems including
     *          sensor calibration, control parameter loading, and safety checks.
     *          Must be called before any control functions are used.
     * 
     * @param[in] vehicle_type Type of vehicle for configuration selection
     * @param[in] frame_class  Frame class for motor mixing configuration
     * 
     * @return true if initialization successful, false if critical failure
     * 
     * @pre Vehicle sensors must be connected and calibrated
     * @post Controller ready for arming and flight operations
     * 
     * @note Initialization may take up to 30 seconds for GPS acquisition
     * @warning Failure to initialize properly will prevent vehicle arming
     */
    bool init(uint8_t vehicle_type, uint8_t frame_class);

    /**
     * @brief Execute main control loop at configured rate
     * 
     * @details Implements the primary flight control algorithm including:
     *          - Sensor data acquisition and filtering
     *          - State estimation and navigation updates  
     *          - Control law computation and output generation
     *          - Safety monitoring and failsafe checks
     * 
     * @note Must be called at consistent intervals (typically 2.5ms)
     * @warning Late or missed calls will trigger failsafe systems
     * 
     * Real-time constraints:
     * - Maximum execution time: 80% of loop period
     * - Jitter tolerance: ±0.1ms
     * - Memory allocation: None (pre-allocated only)
     */
    void update();

    /**
     * @brief Enable or disable safety-critical failsafe monitoring
     * 
     * @details Controls the activation state of various failsafe mechanisms
     *          including battery monitoring, GPS loss detection, and
     *          communication timeouts. Disabling failsafes is only recommended
     *          for ground testing scenarios.
     * 
     * @param[in] enable true to enable failsafe monitoring, false to disable
     * 
     * @warning Disabling failsafes removes critical safety protections
     * @warning Only disable for ground testing - never for flight operations
     * 
     * @see get_failsafe_state() for current failsafe status
     */
    void set_failsafe_enabled(bool enable);

    /**
     * @brief Get current vehicle position estimate with accuracy metrics
     * 
     * @details Returns the current best position estimate from the Extended
     *          Kalman Filter along with accuracy estimates and data source
     *          information for navigation and logging purposes.
     * 
     * @param[out] position     Current position in NED coordinates (meters)
     * @param[out] accuracy_m   Position accuracy estimate in meters (95% confidence)
     * @param[out] source_mask  Bitmask indicating active position sources
     * 
     * @return true if position estimate is valid, false if degraded/unavailable
     * 
     * @retval true  Position estimate available with accuracy < 10m
     * @retval false Position estimate unavailable or accuracy > 10m
     * 
     * @note Position accuracy depends on GPS constellation and environmental conditions
     * @note source_mask bits: GPS=0x01, Optical_Flow=0x02, Beacon=0x04, Visual=0x08
     */
    bool get_position(Vector3f &position, float &accuracy_m, uint8_t &source_mask) const;

private:
    float control_gain_p;      ///< Proportional gain for attitude control
    float control_gain_i;      ///< Integral gain for attitude control  
    float control_gain_d;      ///< Derivative gain for attitude control
    
    bool initialized;          ///< True when controller is fully initialized
    uint32_t last_update_ms;   ///< Timestamp of last successful update call
    
    /**
     * @brief Internal helper for sensor data validation
     * 
     * @details Validates sensor readings against expected ranges and performs
     *          consistency checks between redundant sensors. Used internally
     *          by the main update loop to ensure data quality.
     * 
     * @param[in] sensor_data Raw sensor readings to validate
     * 
     * @return true if sensor data passes validation, false if invalid
     */
    bool validate_sensor_data(const SensorData &sensor_data) const;

    static constexpr float MAX_ROLL_ANGLE_RAD = 0.785f;  ///< Maximum roll angle (45 degrees)
    static constexpr float MAX_PITCH_ANGLE_RAD = 0.785f; ///< Maximum pitch angle (45 degrees)
};

// ============================================================================
// PARAMETER DOCUMENTATION TEMPLATES
// ============================================================================

/**
 * @brief Example parameter group documentation
 * 
 * @details This section demonstrates proper documentation of parameter groups
 *          using the existing @Param tag system integrated with Doxygen
 *          documentation standards.
 */
class ParameterExamples {
public:
    /**
     * @Param{ANGLE_MAX}
     * @DisplayName{Angle Max}
     * @Description{Maximum lean angle in all flight modes}
     * @Units{centidegrees}
     * @Range{1000 8000}
     * @Increment{10}
     * @User{Standard}
     * @brief Maximum vehicle lean angle for attitude control
     * 
     * @details Controls the maximum lean angle the vehicle will attempt in any flight mode.
     *          Reducing this parameter will make the vehicle fly more gently but reduce
     *          maximum acceleration and agility. Values below 2000 (20 degrees) may
     *          prevent effective wind resistance.
     * 
     * @warning Values above 6000 (60 degrees) may cause altitude loss during aggressive maneuvers
     * @note Changes take effect immediately without reboot
     * 
     * Safety considerations:
     * - Minimum value 1000 (10°) ensures stable flight in all conditions
     * - Maximum value 8000 (80°) for expert pilots and racing applications
     * - Default 4500 (45°) provides good balance of performance and safety
     */
    AP_Int16 angle_max;

    /**
     * @Param{RC1_TRIM}
     * @DisplayName{RC Roll Trim}
     * @Description{RC trim (neutral) value for roll/aileron input channel}
     * @Units{PWM}
     * @Range{800 2200}
     * @Increment{1}
     * @User{Standard}
     * @brief RC transmitter trim value for roll control input
     * 
     * @details Sets the PWM value that corresponds to neutral roll input from
     *          the RC transmitter. This value is automatically learned during
     *          RC calibration but can be manually adjusted if needed.
     * 
     * @note Proper RC calibration is essential for safe flight operations
     * @warning Incorrect trim values can cause uncommanded roll movements
     * 
     * Calibration procedure:
     * 1. Center all transmitter sticks and switches
     * 2. Run RC calibration in ground control station
     * 3. Verify neutral stick positions produce zero control inputs
     * 4. Test full stick deflections reach configured endpoints
     */
    AP_Int16 rc1_trim;

    /**
     * @Param{BATT_CAPACITY}
     * @DisplayName{Battery capacity}
     * @Description{Capacity of the battery in mAh when full}
     * @Units{milliampere hour}
     * @Range{50 500000}
     * @Increment{50}
     * @User{Standard}
     * @brief Battery capacity for fuel gauge and failsafe calculations
     * 
     * @details Used to calculate remaining battery percentage and trigger
     *          low battery warnings and failsafes. Should match the actual
     *          usable capacity of your battery pack, which may be less than
     *          the manufacturer's rated capacity.
     * 
     * @warning Incorrect capacity settings can lead to unexpected battery failsafes
     * @note Capacity measurement improves over multiple charge/discharge cycles
     * 
     * Configuration guidelines:
     * - Use actual measured capacity, not manufacturer rating
     * - Account for battery aging and temperature effects  
     * - Conservative estimates improve safety margins
     * - Monitor battery voltage curves during flight testing
     */
    AP_Int32 batt_capacity;

    /**
     * @Param{WP_YAW_BEHAVIOR}
     * @DisplayName{Yaw behavior during missions}
     * @Description{Controls vehicle yaw behavior during waypoint missions}
     * @Values{0:Never change yaw, 1:Face next waypoint, 2:Face next waypoint except RTL, 3:Face along GPS course}
     * @User{Standard}
     * @brief Vehicle yaw behavior during autonomous waypoint navigation
     * 
     * @details Determines how the vehicle orients itself during waypoint navigation:
     *          - 0: Vehicle maintains current heading, no automatic yaw changes
     *          - 1: Vehicle turns to face the next waypoint before moving
     *          - 2: Face next waypoint except during Return to Launch (RTL)
     *          - 3: Vehicle yaws to align with GPS ground track direction
     * 
     * @note Option 1 provides most predictable camera pointing for photography missions
     * @note Option 3 reduces drag for fixed-wing aircraft and improves efficiency
     * @warning Frequent yaw changes may cause motion sickness in passengers
     */
    AP_Int8 wp_yaw_behavior;
};

// ============================================================================
// SAFETY-CRITICAL FUNCTION DOCUMENTATION EXAMPLES
// ============================================================================

/**
 * @brief Safety-critical failsafe function documentation example
 * 
 * @details This function demonstrates documentation requirements for
 *          safety-critical code paths that directly affect flight safety
 *          and vehicle recovery capabilities.
 */
class SafetyCriticalExamples {
public:
    /**
     * @brief Execute emergency landing sequence
     * 
     * @details Initiates immediate autonomous landing sequence in response to
     *          critical system failures. Disables all user inputs and executes
     *          a controlled descent to the nearest suitable landing location.
     *          
     *          Emergency landing phases:
     *          1. Immediate position hold to assess situation
     *          2. Descent to safe altitude (50m AGL minimum)
     *          3. Selection of landing site based on terrain data
     *          4. Final approach with obstacle avoidance
     *          5. Touchdown and motor disarm
     * 
     * @param[in] failure_type Type of failure that triggered emergency landing
     * @param[in] severity     Failure severity level (0=lowest, 255=highest)
     * 
     * @return true if emergency landing initiated successfully
     * 
     * @pre Vehicle must have valid position estimate
     * @pre Attitude control must be functional
     * @post Vehicle will not respond to pilot inputs until landing complete
     * 
     * @warning This function overrides all pilot inputs for safety
     * @warning Cannot be cancelled once initiated - use only for genuine emergencies
     * @warning Requires minimum 20m altitude to execute safe landing
     * 
     * @note Function logs all actions for post-incident analysis
     * @note Compatible with parachute deployment if altitude insufficient
     * 
     * Failure types that trigger emergency landing:
     * - Critical battery voltage (< 10.0V for 6S system)
     * - Multiple sensor failures affecting navigation
     * - Motor/ESC failures in multirotor configuration
     * - Structural damage detected by accelerometer analysis
     * - Loss of primary flight computer communication
     */
    bool emergency_land(uint8_t failure_type, uint8_t severity);

    /**
     * @brief Monitor battery state and trigger warnings/failsafes
     * 
     * @details Continuously monitors battery voltage, current, and capacity
     *          to provide early warnings and execute failsafe actions when
     *          battery levels become critical for flight safety.
     *          
     *          Battery monitoring stages:
     *          1. Normal operation (>50% capacity remaining)
     *          2. Low battery warning (20-50% capacity)
     *          3. Battery failsafe (5-20% capacity) - RTL triggered
     *          4. Critical battery (<5% capacity) - Emergency land
     * 
     * @param[in] voltage_v     Current battery voltage in volts
     * @param[in] current_a     Current draw in amperes (positive = discharge)
     * @param[in] consumed_mah  Total consumed capacity in milliamp-hours
     * 
     * @return Battery state level (0=critical, 1=low, 2=warning, 3=normal)
     * 
     * @warning Critical battery state will force immediate emergency landing
     * @warning Battery failsafe cannot be disabled during flight
     * @warning Voltage sag under load may cause false alarms - monitor current
     * 
     * @note Uses both voltage and capacity-based monitoring for accuracy
     * @note Failsafe thresholds automatically adjust for cell count detection
     * @note Temperature compensation applied when battery temperature available
     * 
     * Safety margins:
     * - Reserve capacity calculation includes RTL power requirements
     * - Voltage thresholds account for battery internal resistance
     * - Current limiting prevents excessive discharge rates
     * - Automatic cell count detection prevents incorrect thresholds
     */
    uint8_t monitor_battery(float voltage_v, float current_a, float consumed_mah);

    /**
     * @brief Validate GPS position quality for navigation safety
     * 
     * @details Performs comprehensive GPS signal quality assessment to ensure
     *          position estimates meet safety requirements for autonomous flight.
     *          Includes satellite count, dilution of precision, and consistency
     *          checks between multiple GPS receivers if available.
     * 
     * @param[in]  gps_data      GPS measurement data structure
     * @param[out] quality_pct   GPS quality percentage (0-100%)
     * @param[out] accuracy_m    Estimated position accuracy in meters
     * 
     * @return true if GPS quality sufficient for navigation, false otherwise
     * 
     * @retval true  GPS meets minimum requirements (HDOP < 2.0, 6+ satellites)
     * @retval false GPS quality insufficient for autonomous flight
     * 
     * @pre GPS receiver must be initialized and receiving data
     * @post Navigation system updated with quality assessment
     * 
     * @warning Poor GPS quality will restrict flight modes and trigger failsafes
     * @warning DGPS/RTK corrections required for precision operations (<1m accuracy)
     * @warning GPS spoofing/jamming can provide false quality indicators
     * 
     * @note Quality assessment considers multipath, atmospheric conditions
     * @note Dual GPS systems provide improved reliability and integrity monitoring
     * @note SBAS corrections automatically used when available
     * 
     * Minimum GPS requirements by flight mode:
     * - Manual modes: No GPS required
     * - Stabilized modes: GPS recommended but not required
     * - Position modes: GPS required, HDOP < 5.0, 4+ satellites
     * - Autonomous modes: GPS required, HDOP < 2.0, 6+ satellites
     * - Precision modes: RTK required, accuracy < 10cm
     */
    bool validate_gps_quality(const GPSData &gps_data, uint8_t &quality_pct, float &accuracy_m);
};

// ============================================================================  
// INTEGRATION WITH EXISTING SYSTEMS
// ============================================================================

/**
 * @brief Example integration with existing ArduPilot @Param system
 * 
 * @details Shows how Doxygen documentation integrates with the existing
 *          parameter metadata system without breaking compatibility.
 *          The @Param tags continue to work for parameter generation while
 *          Doxygen provides enhanced API documentation.
 */
class ExistingSystemIntegration {
    // @Param: EXAMPLE_GAIN
    // @DisplayName: Example Control Gain  
    // @Description: Example parameter with both old and new documentation
    // @Range: 0.1 2.0
    // @User: Advanced
    /**
     * @brief Example control gain parameter with dual documentation
     * 
     * @details This parameter demonstrates how existing @Param documentation
     *          can be enhanced with Doxygen comments for improved API docs
     *          while maintaining backward compatibility with parameter tools.
     * 
     * @note Both documentation styles can coexist during transition period
     */
    AP_Float example_gain;
};

/**
 * @example example_usage.cpp
 * 
 * This example demonstrates proper usage of the documented APIs:
 * 
 * @code
 * // Initialize flight controller
 * FlightController controller;
 * if (!controller.init(VEHICLE_TYPE_COPTER, FRAME_CLASS_QUAD)) {
 *     // Handle initialization failure
 *     return false;
 * }
 * 
 * // Main control loop
 * while (armed) {
 *     controller.update();
 *     
 *     // Check position validity
 *     Vector3f position;
 *     float accuracy;
 *     uint8_t sources;
 *     if (controller.get_position(position, accuracy, sources)) {
 *         // Position is valid, proceed with navigation
 *         navigate_to_waypoint(position);
 *     }
 *     
 *     delay_microseconds(2500); // 400Hz loop rate
 * }
 * @endcode
 */

#endif // DOXYGEN_TEMPLATE_DOCUMENTATION_ONLY

/**
 * @mainpage ArduPilot Documentation Template
 * 
 * @section intro_sec Introduction
 * 
 * This documentation template provides comprehensive examples for documenting
 * ArduPilot code using Doxygen. It demonstrates best practices for safety-critical
 * autonomous vehicle software documentation.
 * 
 * @section template_usage Template Usage
 * 
 * Copy and adapt the examples in this file when documenting ArduPilot code:
 * 
 * - Use the function templates for public API documentation
 * - Follow the class documentation pattern for major components  
 * - Apply safety-critical documentation for flight control functions
 * - Integrate with existing @Param system for parameter documentation
 * 
 * @section safety_requirements Safety Requirements
 * 
 * All safety-critical functions must include:
 * - @warning tags for potential safety issues
 * - @note tags for operational considerations
 * - Comprehensive parameter validation documentation
 * - Pre/post condition specifications
 * - Real-time performance constraints
 * 
 * @section contributing Contributing
 * 
 * When adding documentation:
 * 1. Use this template as a starting point
 * 2. Include comprehensive parameter documentation  
 * 3. Document all safety implications
 * 4. Provide usage examples for complex APIs
 * 5. Maintain consistency with existing documentation style
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 */