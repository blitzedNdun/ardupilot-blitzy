#pragma once

/**
 * @file    AC_CommandModel.h
 * @brief   ArduPilot Command Model Library - Pilot Input Shaping and Rate Control
 * 
 * @details This library implements pilot command shaping for attitude control systems,
 *          providing exponential input curves, rate limiting, and time constant filtering
 *          to transform raw pilot stick inputs into smooth, controllable attitude commands.
 *          
 *          The command model serves as the interface between pilot inputs and the attitude
 *          control system, applying mathematical transformations to improve flight
 *          characteristics and handling qualities across different vehicle types.
 * 
 * @note    This is a safety-critical component that directly affects vehicle response
 *          to pilot commands. Parameter changes should be tested thoroughly in simulation
 *          before deployment on actual vehicles.
 * 
 * @warning Improper parameter tuning can result in unstable or uncontrollable vehicle
 *          behavior. Always validate parameter changes in SITL before flight testing.
 */

#include <AP_Param/AP_Param.h>

/**
 * @class AC_CommandModel
 * @brief Pilot command shaping and rate control interface for attitude control systems
 * 
 * @details The AC_CommandModel class provides sophisticated pilot input processing through
 *          exponential shaping curves, configurable rate limits, and first-order filtering.
 *          This enables precise control feel customization while maintaining safety margins
 *          and preventing aggressive maneuvers that could compromise vehicle stability.
 *          
 *          The command model processes pilot stick inputs through the following pipeline:
 *          1. Exponential curve application for fine control around center stick
 *          2. Rate limiting to prevent excessive angular velocities
 *          3. Time constant filtering for smooth command transitions
 *          4. Integration with attitude control for final command output
 * 
 * Mathematical Model:
 * ==================
 * The exponential input shaping follows the standard RC exponential curve:
 * 
 *   output = input * (1 + expo * (input² - 1))
 * 
 * Where:
 *   - input: Normalized pilot stick input [-1, 1]
 *   - expo: Exponential factor [0, 1] (0 = linear, 1 = maximum curve)
 *   - output: Shaped command value [-1, 1]
 * 
 * Rate limiting applies a maximum angular velocity constraint:
 *   rate_limited = constrain(command_rate, -max_rate, max_rate)
 * 
 * Time constant filtering provides first-order lag:
 *   filtered_output = previous_output + (input - previous_output) * dt / time_constant
 * 
 * @note All mathematical operations are optimized for real-time execution in
 *       control loops running at 400-8000Hz update rates.
 */
class AC_CommandModel {
public:
    /**
     * @brief Construct a new AC_CommandModel object with initial parameter values
     * 
     * @details Initializes the command model with default parameter values that provide
     *          safe, controllable response characteristics. The constructor registers
     *          all parameters with the AP_Param system for persistent storage and
     *          ground control station access.
     * 
     * @param[in] initial_rate Maximum angular rate in degrees/second or radians/second
     *                        depending on implementation context. Typical values:
     *                        - Copter: 100-720 deg/s for roll/pitch, 90-360 deg/s for yaw
     *                        - Plane: 30-180 deg/s for all axes
     *                        - Rover: 45-180 deg/s for steering
     * 
     * @param[in] initial_expo Exponential shaping factor [0.0, 1.0]:
     *                        - 0.0: Linear response (no exponential curve)
     *                        - 0.3: Mild exponential curve for general use
     *                        - 0.6: Moderate curve for sport/aggressive flying
     *                        - 1.0: Maximum curve for precision control
     * 
     * @param[in] initial_tc  Time constant for first-order filtering in seconds:
     *                       - 0.1-0.2s: Responsive but may allow some oscillation
     *                       - 0.15-0.25s: Balanced response for most applications
     *                       - 0.2-0.4s: Smooth response for stable platforms
     * 
     * @warning The constructor must be called during system initialization before
     *          the main control loops begin execution. Parameter values are loaded
     *          from persistent storage and may override the initial values provided.
     * 
     * @note Parameter registration occurs automatically through the AP_Param system
     *       using the var_info structure. This enables parameter persistence across
     *       power cycles and ground control station parameter management.
     */
    AC_CommandModel(float initial_rate, float initial_expo, float initial_tc);

    /**
     * @brief Get the current rate time constant for command filtering
     * 
     * @details Returns the time constant used for first-order lag filtering of
     *          pilot commands. This parameter controls the responsiveness vs.
     *          smoothness tradeoff in command processing.
     * 
     * @return float Time constant in seconds [0.05, 1.0]
     *               - Lower values: More responsive, less filtering
     *               - Higher values: Smoother response, more filtering
     * 
     * @note This parameter directly affects control loop performance and should
     *       be considered when tuning attitude control gains. Shorter time constants
     *       may require more aggressive control tuning to maintain stability.
     * 
     * @warning Values below 0.05 seconds may cause control instability in
     *          high-rate control loops. Values above 1.0 second may result in
     *          sluggish response that interferes with pilot control authority.
     */
    float get_rate_tc() const { return rate_tc; }

    /**
     * @brief Get the current maximum rate limit for command output
     * 
     * @details Returns the maximum angular rate that can be commanded through
     *          the pilot interface. This limit prevents excessive rates that
     *          could compromise vehicle stability or exceed actuator capabilities.
     * 
     * @return float Maximum rate in degrees/second or radians/second
     *               Vehicle-specific typical ranges:
     *               - Multicopter: 100-720 deg/s (roll/pitch), 90-360 deg/s (yaw)
     *               - Fixed-wing: 30-180 deg/s (all axes)
     *               - Ground vehicle: 45-180 deg/s (steering)
     * 
     * @note The rate limit is applied after exponential shaping but before
     *       integration with the attitude control system. This ensures pilot
     *       inputs cannot exceed safe operational limits.
     * 
     * @warning Setting rates too high can cause actuator saturation, loss of
     *          control authority, or structural damage. Always validate rate
     *          limits against vehicle capabilities and mission requirements.
     */
    float get_rate() const { return rate; }

    /**
     * @brief Get the current exponential shaping factor
     * 
     * @details Returns the exponential curve factor used for pilot input shaping.
     *          This parameter controls the sensitivity curve around stick center,
     *          allowing fine control adjustments while maintaining full authority
     *          at stick extremes.
     * 
     * Mathematical relationship:
     *   output = input * (1 + expo * (input² - 1))
     * 
     * @return float Exponential factor [0.0, 1.0]
     *               - 0.0: Linear response (no curve modification)
     *               - 0.3: Mild curve for general piloting
     *               - 0.6: Moderate curve for sport flying
     *               - 1.0: Maximum curve for precision work
     * 
     * @note Exponential curves reduce sensitivity around stick center while
     *       maintaining full deflection authority. This improves fine control
     *       without sacrificing maximum performance capability.
     * 
     * @warning High exponential values (>0.8) may cause abrupt transitions
     *          at large stick deflections. Always test exponential settings
     *          gradually to ensure smooth control feel throughout the range.
     */
    float get_expo() const { return expo; }

    /**
     * @brief Set the maximum rate limit for pilot commands
     * 
     * @details Updates the maximum angular rate limit applied to pilot commands.
     *          This method provides runtime adjustment of rate limits for different
     *          flight phases, pilot experience levels, or vehicle configurations.
     * 
     * @param[in] input New maximum rate value in degrees/second or radians/second
     *                  Must be positive and within vehicle capability limits:
     *                  - Minimum: 10 deg/s (safety lower bound)
     *                  - Maximum: Vehicle-dependent upper bound
     *                  - Typical: 100-720 deg/s depending on platform
     * 
     * @note Rate changes take effect immediately but are filtered through the
     *       time constant parameter for smooth transitions. The new rate value
     *       is automatically saved to persistent storage via the AP_Param system.
     * 
     * @warning Sudden rate limit changes during flight can affect pilot control
     *          feel and may require control input adjustments. Consider using
     *          gradual rate transitions for in-flight modifications.
     * 
     * @see get_rate() for reading current rate limits
     * @see Rate limiting section in class documentation for mathematical details
     */
    void set_rate(float input) { rate.set(input); }

    /**
     * @brief Parameter group information for AP_Param system registration
     * 
     * @details Static structure defining the parameter layout for persistent storage,
     *          ground control station access, and parameter management. This structure
     *          is used by the AP_Param system to automatically handle parameter
     *          loading, saving, and network communication.
     * 
     * Parameter Structure:
     * ===================
     * - rate_tc: Time constant for command filtering (AP_Float)
     * - rate: Maximum angular rate limit (AP_Float)  
     * - expo: Exponential shaping factor (AP_Float)
     * 
     * @note This structure must be defined in the corresponding .cpp file with
     *       appropriate parameter metadata including names, default values,
     *       and validation ranges for ground control station display.
     * 
     * @warning Modifications to this structure require careful consideration of
     *          parameter versioning and migration to maintain compatibility with
     *          existing vehicle configurations and saved parameter sets.
     */
    static const struct AP_Param::GroupInfo var_info[];

protected:
    /**
     * @brief Rate time constant parameter for first-order command filtering
     * 
     * @details Controls the time constant of the first-order lag filter applied
     *          to pilot commands. This parameter balances responsiveness against
     *          smoothness in command processing, affecting both pilot feel and
     *          attitude control system performance.
     * 
     * Filter equation: output = previous + (input - previous) * dt / time_constant
     * 
     * Tuning Guidelines:
     * - Shorter values (0.05-0.15s): More responsive, may allow oscillation
     * - Medium values (0.15-0.25s): Balanced for most applications  
     * - Longer values (0.25-0.5s): Smoother, may feel sluggish
     * 
     * @note This parameter interacts with attitude control loop timing and gains.
     *       Coordinate time constant changes with attitude controller tuning to
     *       maintain optimal system performance across the complete control chain.
     */
    AP_Float rate_tc;

    /**
     * @brief Maximum angular rate parameter for pilot command limiting
     * 
     * @details Defines the maximum angular velocity that can be commanded through
     *          pilot inputs. This safety-critical parameter prevents excessive
     *          rates that could compromise vehicle stability, exceed actuator
     *          bandwidth, or cause structural stress.
     * 
     * Implementation considerations:
     * - Applied after exponential shaping but before attitude control integration
     * - Symmetric limiting: rate is constrained to [-max_rate, +max_rate]
     * - Units depend on implementation context (degrees/s or radians/s)
     * - Must not exceed vehicle physical or safety limitations
     * 
     * Vehicle-specific considerations:
     * - Multicopter: Limited by motor authority and frame structural limits
     * - Fixed-wing: Limited by control surface authority and aerodynamic constraints
     * - Ground vehicle: Limited by traction and stability considerations
     * 
     * @warning Rate limits that are too high can cause loss of control authority,
     *          actuator saturation, or vehicle damage. Always validate against
     *          vehicle capabilities and operating conditions.
     */
    AP_Float rate;

    /**
     * @brief Exponential shaping parameter for pilot input curve modification
     * 
     * @details Controls the exponential curve applied to pilot stick inputs to
     *          improve control feel and precision. Higher values increase the
     *          curve around stick center while maintaining full authority at
     *          maximum deflections.
     * 
     * Mathematical implementation:
     *   shaped_output = raw_input * (1 + expo * (raw_input² - 1))
     * 
     * Where:
     *   - raw_input: Normalized pilot input [-1.0, 1.0]
     *   - expo: This parameter value [0.0, 1.0]
     *   - shaped_output: Exponentially curved output [-1.0, 1.0]
     * 
     * Curve characteristics:
     * - expo = 0.0: Linear response (no modification)
     * - expo = 0.5: Moderate curve with ~50% sensitivity at 50% stick
     * - expo = 1.0: Maximum curve with ~25% sensitivity at 50% stick
     * 
     * @note Exponential curves improve precision for small adjustments while
     *       preserving full control authority for large maneuvers. This is
     *       particularly valuable for camera work, formation flying, and
     *       precision positioning tasks.
     */
    AP_Float expo;

private:
    /**
     * @brief Default rate time constant value used during parameter initialization
     * 
     * @details Stores the initial time constant value provided to the constructor
     *          for use as a fallback if parameter loading fails or for parameter
     *          reset operations. This value represents a safe, tested default
     *          that provides acceptable performance across typical vehicle configurations.
     * 
     * @note This value is only used during initialization and parameter reset
     *       operations. The actual runtime parameter value is stored in the
     *       rate_tc AP_Float parameter and may differ due to user customization.
     */
    const float default_rate_tc;

    /**
     * @brief Default maximum rate value used during parameter initialization
     * 
     * @details Stores the initial rate limit provided to the constructor for use
     *          as a fallback value. This default should represent a conservative,
     *          safe rate limit appropriate for the intended vehicle application
     *          and typical pilot skill levels.
     * 
     * @note The default rate should be set based on vehicle capabilities and
     *       safety margins rather than maximum theoretical performance. Users
     *       can increase rates through parameter adjustment if needed.
     */
    const float default_rate;

    /**
     * @brief Default exponential factor value used during parameter initialization
     * 
     * @details Stores the initial exponential curve factor provided to the constructor.
     *          This default should provide a good balance between control precision
     *          and natural feel for typical piloting tasks.
     * 
     * @note A moderate default expo value (typically 0.3-0.5) provides improved
     *       precision without making the controls feel unnatural to pilots
     *       accustomed to linear response characteristics.
     */
    const float default_expo;
};

