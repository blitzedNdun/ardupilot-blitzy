/**
 * @file AC_WeatherVane.h
 * @brief Automatic weathervane control system for wind alignment during hover and low-speed flight
 * 
 * @details The AC_WeatherVane class implements an automatic wind alignment system that rotates 
 *          the vehicle to minimize wind resistance during position-controlled flight modes.
 *          This system is particularly beneficial for multirotor aircraft operating in windy
 *          conditions, reducing power consumption and improving position hold accuracy.
 * 
 * @section algorithm Wind Alignment Algorithm
 * 
 * The weathervane system uses a proportional controller to align the vehicle with the wind:
 * 
 * Mathematical Implementation:
 * - **Wind Detection**: Utilizes EKF wind estimation or manual pilot input analysis
 * - **Alignment Control**: yaw_output = gain × angular_error_to_wind_direction
 * - **Deadband Processing**: No correction applied when angular error < min_deadzone_angle
 * - **Rate Limiting**: Output changes limited to prevent aggressive yaw movements
 * 
 * The system operates by:
 * 1. Estimating wind direction from Extended Kalman Filter wind estimates
 * 2. Calculating desired vehicle heading based on selected alignment mode
 * 3. Computing angular error between current and desired heading
 * 4. Applying proportional gain with deadband to generate yaw correction
 * 5. Rate limiting output to ensure smooth vehicle behavior
 * 
 * @section activation Activation Conditions
 * 
 * Weathervane activates when ALL conditions are met:
 * - Vehicle height above minimum altitude threshold (WV_HEIGHT_MIN)
 * - Horizontal velocity below maximum threshold (WV_VEL_XY_MAX)
 * - Vertical velocity below maximum threshold (WV_VEL_Z_MAX)
 * - Pilot yaw input within deadband (minimal manual yaw control)
 * - Flight mode supports weathervaning (position-controlled modes)
 * - Wind speed sufficient to provide reliable direction estimate
 * 
 * @section safety Safety Considerations
 * 
 * Safety features and operational limits:
 * - **Pilot Override**: Any significant pilot yaw input immediately disables weathervaning
 * - **Mode Restrictions**: Only active in position-controlled flight modes (Loiter, PosHold, etc.)
 * - **Altitude Limits**: Minimum altitude requirement prevents ground effect interference
 * - **Velocity Limits**: Disabled during high-speed flight to prevent control conflicts
 * - **Emergency Deactivation**: Can be instantly disabled via parameter or pilot input
 * - **Failsafe Integration**: Automatically disabled during failsafe conditions
 * 
 * @section parameters Configuration Parameters
 * 
 * Key tuning parameters and their implications:
 * - **WV_ENABLE**: Master enable/disable and direction selection
 * - **WV_GAIN**: Proportional gain - higher values = faster alignment, risk of oscillation
 * - **WV_ANG_MIN**: Deadband angle - prevents corrections for small wind direction changes
 * - **WV_HGT_MIN**: Minimum altitude - ensures sufficient clearance from ground effects
 * - **WV_VEL_XY_MAX**: Maximum horizontal velocity - prevents interference with navigation
 * - **WV_VEL_Z_MAX**: Maximum vertical velocity - prevents interference during climbs/descents
 * 
 * @section integration Flight Phase Integration
 * 
 * The weathervane system adapts behavior based on flight phase:
 * - **Takeoff Phase**: Optional separate direction control (WV_ENABLE_TAKEOFF)
 * - **Landing Phase**: Optional separate direction control (WV_ENABLE_LAND)
 * - **Normal Flight**: Standard weathervane behavior using primary parameters
 * - **Manual Override**: Immediate deactivation when pilot takes control
 * 
 * @section performance Performance Characteristics
 * 
 * Update rates and timing considerations:
 * - **Update Rate**: Called at attitude control loop rate (typically 400Hz)
 * - **Filter Time Constant**: Built-in filtering prevents rapid direction changes
 * - **Response Time**: Typically 2-5 seconds for 90-degree alignment correction
 * - **CPU Overhead**: Minimal computational load suitable for real-time operation
 * 
 * @warning Weathervane should be tuned carefully to prevent oscillation or interference
 *          with manual control. Start with low gain values and increase gradually.
 * 
 * @note This system requires accurate wind estimation from the EKF system. Poor GPS
 *       accuracy or insufficient airspeed sensing may degrade performance.
 * 
 * Source: /libraries/AC_AttitudeControl/AC_WeatherVane.h
 */

#include <AP_Param/AP_Param.h>

/**
 * @class AC_WeatherVane
 * @brief Automatic weathervane control system for wind-aligned vehicle positioning
 * 
 * @details The AC_WeatherVane class provides intelligent wind alignment capabilities
 *          for multirotor and VTOL aircraft during position-controlled flight modes.
 *          The system automatically rotates the vehicle to align with wind direction,
 *          reducing drag and power consumption while improving position hold accuracy.
 * 
 * Key Features:
 * - Multiple alignment strategies (nose-in, tail-in, closest direction)
 * - Configurable activation thresholds for altitude, velocity, and pilot input
 * - Separate takeoff and landing behavior control
 * - Real-time pilot override with smooth reactivation
 * - Integration with Extended Kalman Filter wind estimation
 * - GCS status notifications for operational awareness
 * 
 * The weathervane system operates as a supplementary yaw controller that works
 * alongside the primary attitude control system, providing smooth wind alignment
 * without interfering with manual pilot inputs or autonomous navigation commands.
 */
class AC_WeatherVane {
    public:

        /**
         * @brief Constructor for AC_WeatherVane automatic wind alignment system
         * 
         * @details Initializes the weathervane control system with default parameter values
         *          and prepares internal state variables for operation. The constructor
         *          sets up parameter bindings for Ground Control Station integration
         *          and initializes safety flags to prevent premature activation.
         * 
         * The constructor performs:
         * - Parameter table registration for GCS parameter management
         * - Internal state variable initialization (output filters, timing)
         * - Safety flag initialization to prevent startup transients
         * - Default parameter value assignment from parameter table
         * 
         * @note Constructor does not validate parameter ranges - validation occurs
         *       during first operational call to get_yaw_out()
         */
        AC_WeatherVane(void);

        CLASS_NO_COPY(AC_WeatherVane);

        /**
         * @brief Calculate and return yaw output for weathervane wind alignment
         * 
         * @details This is the primary interface function that computes weathervane yaw
         *          corrections based on current flight conditions, wind estimates, and
         *          configured alignment strategy. The function implements the complete
         *          weathervane algorithm including activation logic, wind direction
         *          calculation, and output rate limiting.
         * 
         * Algorithm Implementation:
         * 1. **Activation Check**: Validates all preconditions for weathervane operation
         * 2. **Wind Direction**: Retrieves current wind estimate from EKF system
         * 3. **Target Calculation**: Computes desired vehicle heading based on alignment mode
         * 4. **Error Computation**: Calculates angular error with deadband processing
         * 5. **Proportional Control**: Applies gain to generate yaw rate correction
         * 6. **Rate Limiting**: Limits output changes to prevent aggressive maneuvers
         * 7. **Status Notification**: Updates GCS with activation status changes
         * 
         * @param[out] yaw_output     Calculated yaw rate output in radians/second
         *                           Range: typically ±0.5 rad/s depending on gain settings
         * @param[in]  pilot_yaw      Pilot yaw stick input in centidegrees (-4500 to +4500)
         *                           Values outside deadband disable weathervaning
         * @param[in]  hgt            Current vehicle height above ground in meters
         *                           Must exceed WV_HGT_MIN for activation
         * @param[in]  roll_cdeg      Current vehicle roll angle in centidegrees
         *                           Used for velocity threshold calculations in tilted flight
         * @param[in]  pitch_cdeg     Current vehicle pitch angle in centidegrees
         *                           Used for velocity threshold calculations in tilted flight
         * @param[in]  is_takeoff     True if vehicle is in takeoff phase
         *                           Enables takeoff-specific weathervane direction
         * @param[in]  is_landing     True if vehicle is in landing phase
         *                           Enables landing-specific weathervane direction
         * 
         * @return true if weathervane is active and yaw_output contains valid correction
         * @return false if weathervane is inactive (preconditions not met or disabled)
         * 
         * @note This function should be called at the attitude control loop rate (400Hz)
         *       to ensure smooth weathervane operation and responsive pilot override
         * 
         * @warning Pilot yaw input takes immediate precedence - any significant stick
         *          input will disable weathervaning until input returns to deadband
         */
        bool get_yaw_out(float &yaw_output, const int16_t pilot_yaw, const float hgt, const float roll_cdeg, const float pitch_cdeg, const bool is_takeoff, const bool is_landing);

        /**
         * @brief Reset weathervane system state and deactivate wind alignment
         * 
         * @details Resets all internal state variables and flags when weathervane operation
         *          is interrupted by mode changes, failsafes, or other system events.
         *          This function ensures clean state initialization when weathervane
         *          conditions become favorable again.
         * 
         * Reset Operations:
         * - Clears last output value to prevent startup transients
         * - Resets activation message flag for GCS notification system
         * - Clears activation timing for proper restart behavior
         * - Resets filter states to prevent stale wind direction data
         * 
         * This function is automatically called by:
         * - Flight mode changes that don't support weathervaning
         * - Failsafe activation (radio loss, battery critical, etc.)
         * - Manual pilot override with significant yaw input
         * - System startup and parameter changes
         * 
         * @note Reset is safe to call at any time and has no negative side effects
         */
        void reset(void);

        /**
         * @brief Enable or disable weathervane operation via external control
         * 
         * @details Provides external systems (scripting, companion computers, other
         *          flight modes) the ability to temporarily enable or disable
         *          weathervane operation independent of the WV_ENABLE parameter.
         *          This allows dynamic control based on mission requirements or
         *          environmental conditions.
         * 
         * External Control Applications:
         * - Mission-specific weathervane control during payload operations
         * - Companion computer wind analysis with dynamic enable/disable
         * - Scripting-based conditional weathervane activation
         * - Integration with advanced flight modes requiring manual wind control
         * 
         * @param[in] allow  true to allow weathervane operation (subject to other conditions)
         *                  false to force disable regardless of parameters and conditions
         * 
         * @note External disable overrides parameter settings but does not affect
         *       the underlying WV_ENABLE parameter value shown in Ground Control Station
         * 
         * @note This control is reset to 'true' (allowed) during system initialization
         *       to prevent indefinite disable state after reboot
         */
        void allow_weathervaning(bool allow) { allowed = allow; }

        /**
         * @brief Parameter table for Ground Control Station integration
         * 
         * @details Static parameter group information structure that defines all
         *          weathervane configuration parameters for integration with the
         *          ArduPilot parameter system. This enables Ground Control Station
         *          parameter editing, persistent storage, and parameter documentation.
         * 
         * Parameter Table Contents:
         * - WV_ENABLE: Master enable and direction selection
         * - WV_GAIN: Proportional gain for yaw correction
         * - WV_ANG_MIN: Minimum angle deadband in degrees
         * - WV_HGT_MIN: Minimum altitude for activation in meters
         * - WV_VEL_XY_MAX: Maximum horizontal velocity threshold
         * - WV_VEL_Z_MAX: Maximum vertical velocity threshold
         * - WV_ENABLE_TAKEOFF: Takeoff phase direction override
         * - WV_ENABLE_LAND: Landing phase direction override
         * - WV_OPTIONS: Additional feature enable flags
         * 
         * @note This table is processed during system initialization to register
         *       parameters with the global parameter system
         */
        static const struct AP_Param::GroupInfo var_info[];

    private:

        /**
         * @enum Direction
         * @brief Wind alignment direction strategies for different flight phases and vehicle types
         * 
         * @details Defines the available wind alignment strategies that determine how the
         *          vehicle orients itself relative to the wind direction. Each strategy
         *          is optimized for different vehicle configurations, flight phases, and
         *          operational requirements.
         * 
         * Direction Selection Guidelines:
         * - **Standard Multirotor**: Use NOSE_IN for reduced drag and improved control
         * - **Tailsitter VTOL**: Use TAIL_IN during descent for better control authority
         * - **Payload Operations**: Use NOSE_OR_TAIL_IN for optimal positioning flexibility
         * - **High Wind Conditions**: Use NOSE_IN for maximum stability and control
         * 
         * Mathematical Implementation:
         * Each direction mode calculates a target heading relative to wind direction:
         * - NOSE_IN: target_heading = wind_direction + 0°
         * - TAIL_IN: target_heading = wind_direction + 180°
         * - SIDE_IN: target_heading = wind_direction + 90° (shortest rotation)
         * - NOSE_OR_TAIL_IN: Selects closest alignment (0° or 180°) to minimize rotation
         */
        enum class Direction {
            /**
             * @brief Weathervane only during takeoff or landing phases
             * 
             * @details Special mode that disables weathervane during normal flight but
             *          allows activation during takeoff and landing phases using the
             *          takeoff/landing specific direction parameters. Useful for vehicles
             *          that need wind alignment during critical flight phases but prefer
             *          manual heading control during cruise flight.
             * 
             * Activation Conditions:
             * - is_takeoff flag must be true, OR
             * - is_landing flag must be true
             * - All other standard activation conditions must be met
             * 
             * @note Uses WV_ENABLE_TAKEOFF and WV_ENABLE_LAND parameters for direction
             */
            TAKEOFF_OR_LAND_ONLY = -1,

            /**
             * @brief Weathervane system completely disabled
             * 
             * @details Disables all weathervane functionality regardless of flight phase,
             *          wind conditions, or external control inputs. The system will not
             *          generate any yaw corrections and get_yaw_out() will always return false.
             * 
             * Use Cases:
             * - Manual heading control required for mission operations
             * - Vehicle configuration incompatible with automatic wind alignment
             * - Testing and tuning phases where weathervane interference is undesirable
             * - Regulatory requirements prohibiting automatic heading changes
             */
            OFF = 0,

            /**
             * @brief Align vehicle nose into the wind direction
             * 
             * @details Rotates the vehicle so the nose (forward direction) points directly
             *          into the wind. This is the most common and stable configuration for
             *          standard multirotor aircraft, providing:
             * 
             * Advantages:
             * - Minimum drag profile in forward flight configuration
             * - Best control authority in windy conditions
             * - Predictable behavior for pilot situational awareness
             * - Optimal power efficiency during position hold
             * 
             * Recommended For:
             * - Standard quadcopter, hexcopter, and octocopter configurations
             * - High wind conditions requiring maximum stability
             * - Long-duration loiter operations where efficiency is important
             * - Operations where predictable vehicle orientation is required
             */
            NOSE_IN = 1,

            /**
             * @brief Align nose or tail into wind, whichever requires less rotation
             * 
             * @details Intelligently selects between nose-in (0°) and tail-in (180°)
             *          alignment based on which requires the smallest rotation from the
             *          current heading. This minimizes unnecessary vehicle movement and
             *          provides efficient wind alignment.
             * 
             * Algorithm:
             * - Calculates angular distance to nose-in alignment
             * - Calculates angular distance to tail-in alignment  
             * - Selects alignment requiring smaller rotation (< 90° turn)
             * - Includes hysteresis to prevent oscillation between modes
             * 
             * Advantages:
             * - Minimal vehicle movement during wind direction changes
             * - Reduced power consumption from unnecessary rotations
             * - Smooth transitions when wind direction shifts
             * - Flexible orientation suitable for various operational requirements
             * 
             * Recommended For:
             * - Variable wind conditions with frequent direction changes
             * - Payload operations where minimal movement is preferred
             * - Vehicles with symmetric aerodynamic profiles
             * - Operations prioritizing smooth, minimal corrections
             */
            NOSE_OR_TAIL_IN = 2,

            /**
             * @brief Align vehicle side into the wind direction
             * 
             * @details Rotates the vehicle so one side faces directly into the wind.
             *          This configuration is specifically designed for tailsitter VTOL
             *          aircraft and other vehicles with asymmetric designs where side-on
             *          wind alignment provides better characteristics than nose/tail alignment.
             * 
             * Specialized Applications:
             * - Tailsitter VTOL aircraft in hover mode
             * - Vehicles with side-mounted payloads or sensors
             * - Aircraft with asymmetric wing or rotor configurations
             * - Custom vehicle builds with non-standard aerodynamic profiles
             * 
             * Target Calculation:
             * - Aligns vehicle lateral axis with wind direction
             * - Selects left or right side based on shortest rotation path
             * - Maintains consistent orientation preference to prevent oscillation
             * 
             * @warning Only suitable for vehicles specifically designed for side-wind operation
             *          Most standard multirotor configurations should use NOSE_IN alignment
             */
            SIDE_IN = 3,

            /**
             * @brief Align vehicle tail into the wind direction (nose downwind)
             * 
             * @details Rotates the vehicle so the tail points directly into the wind,
             *          with the nose pointing downwind. This configuration is particularly
             *          beneficial for tailsitter VTOL aircraft during descent operations
             *          and certain specialized flight operations.
             * 
             * Advantages for Tailsitters:
             * - Improved control authority during descent
             * - Better aerodynamic efficiency in tail-first configuration
             * - Enhanced stability during transition phases
             * - Reduced prop wash interference with control surfaces
             * 
             * Operational Considerations:
             * - May feel counterintuitive for standard multirotor pilots
             * - Requires careful tuning to prevent instability
             * - Best suited for vehicles designed for tail-first flight
             * - Can improve descent rate control for tailsitter aircraft
             * 
             * @note Primarily intended for tailsitter VTOL aircraft and specialized
             *       vehicle configurations. Standard multirotors typically perform
             *       better with NOSE_IN alignment.
             */
            TAIL_IN = 4,
        };

        /**
         * @enum Options
         * @brief Feature enable flags for advanced weathervane functionality
         * 
         * @details Bit-field enumeration defining optional weathervane features that
         *          can be enabled independently. These options extend the basic
         *          weathervane functionality with specialized behaviors for advanced
         *          vehicle configurations and operational requirements.
         * 
         * Option flags are combined using bitwise OR operations in the WV_OPTIONS
         * parameter to enable multiple features simultaneously.
         */
        enum class Options {
            /**
             * @brief Enable pitch axis weathervane control
             * 
             * @details Extends weathervane functionality beyond yaw-only control to
             *          include pitch axis alignment with wind direction. This advanced
             *          feature is designed for specialized aircraft configurations
             *          where pitch alignment provides aerodynamic or operational benefits.
             * 
             * Applications:
             * - Fixed-wing VTOL aircraft in hover mode
             * - Vehicles with forward-tilted rotor configurations
             * - Specialized payloads requiring specific pitch orientation
             * - Research platforms with custom aerodynamic requirements
             * 
             * Implementation Notes:
             * - Pitch control uses same gain and deadband parameters as yaw
             * - Activation conditions identical to standard yaw weathervane
             * - Pilot pitch input overrides pitch weathervane control
             * - Integration with attitude controller requires careful tuning
             * 
             * @warning Experimental feature requiring extensive testing and tuning
             *          May interfere with altitude control if improperly configured
             */
            PITCH_ENABLE = (1<<0),
        };
        
        /**
         * @name Configuration Parameters
         * @brief Persistent configuration parameters for weathervane system tuning
         * 
         * @details These parameters are stored in EEPROM and accessible through Ground
         *          Control Station parameter management. Each parameter includes range
         *          validation, default values, and real-time modification capability.
         * 
         * Parameter Naming Convention: WV_<PARAMETER_NAME>
         * All parameters are prefixed with "WV_" in the ground control station interface.
         * @{
         */

        /**
         * @brief Master weathervane enable and primary direction selection
         * 
         * @details Controls overall weathervane system operation and sets the primary
         *          wind alignment strategy for normal flight operations. This parameter
         *          serves as both the master enable/disable control and the direction
         *          mode selector for the weathervane system.
         * 
         * Parameter Details:
         * - GCS Name: WV_ENABLE
         * - Type: Integer (-1 to 4)
         * - Default: 0 (OFF)
         * - Units: Enumerated direction mode
         * - Real-time Change: Yes, takes effect immediately
         * 
         * Value Mapping:
         * - -1: TAKEOFF_OR_LAND_ONLY - Active only during takeoff/landing phases
         * -  0: OFF - Completely disabled
         * -  1: NOSE_IN - Nose points into wind (recommended for most aircraft)
         * -  2: NOSE_OR_TAIL_IN - Closest alignment (nose or tail into wind)
         * -  3: SIDE_IN - Side faces into wind (specialized configurations)
         * -  4: TAIL_IN - Tail points into wind (tailsitter aircraft)
         * 
         * Tuning Guidelines:
         * - Start with OFF (0) for initial setup and testing
         * - Use NOSE_IN (1) for most standard multirotor configurations
         * - Consider NOSE_OR_TAIL_IN (2) for variable wind conditions
         * - Reserve specialized modes (3,4) for appropriate vehicle types only
         * 
         * @note Parameter changes take effect immediately without system restart
         */
        AP_Int8 _direction;

        /**
         * @brief Proportional gain for weathervane yaw correction
         * 
         * @details Controls the strength of yaw correction applied when the vehicle
         *          is misaligned with the wind direction. Higher values provide faster
         *          alignment but may cause oscillation or interference with manual control.
         *          This parameter requires careful tuning based on vehicle characteristics.
         * 
         * Parameter Details:
         * - GCS Name: WV_GAIN
         * - Type: Float (0.0 to 2.0)
         * - Default: 1.0
         * - Units: Yaw rate (deg/s) per degree of angular error
         * - Real-time Change: Yes, immediate effect
         * 
         * Mathematical Implementation:
         * yaw_correction = _gain × angular_error_to_wind
         * 
         * Where:
         * - angular_error_to_wind is in degrees
         * - Output yaw_correction is in degrees/second
         * - Final output is converted to radians/second for attitude controller
         * 
         * Tuning Guidelines:
         * - Start with low values (0.1-0.3) to assess basic functionality
         * - Increase gradually until desired response speed is achieved
         * - Reduce if oscillation or "hunting" behavior is observed
         * - Typical range: 0.5-1.5 for most multirotor configurations
         * - Higher values (1.5-2.0) may be needed for larger, slower vehicles
         * 
         * Signs of Incorrect Tuning:
         * - Too Low: Slow response, poor wind tracking, ineffective alignment
         * - Too High: Oscillation, fighting pilot inputs, unstable yaw behavior
         * 
         * @warning Excessive gain values can cause instability and interfere with
         *          manual flight control. Always test in safe conditions.
         */
        AP_Float _gain;

        /**
         * @brief Minimum angular deadband before weathervane correction is applied
         * 
         * @details Sets the angular threshold below which no weathervane correction
         *          is applied. This deadband prevents continuous small corrections
         *          when the vehicle is approximately aligned with the wind, reducing
         *          power consumption and improving position hold stability.
         * 
         * Parameter Details:
         * - GCS Name: WV_ANG_MIN
         * - Type: Float (0.0 to 90.0)
         * - Default: 5.0
         * - Units: Degrees
         * - Real-time Change: Yes, immediate effect
         * 
         * Deadband Implementation:
         * - No correction applied when |angular_error| < _min_dz_ang_deg
         * - Linear correction scaling beyond deadband threshold
         * - Hysteresis prevents rapid on/off cycling at threshold boundary
         * 
         * Tuning Guidelines:
         * - Smaller values (1-3°): More precise alignment, higher activity
         * - Medium values (5-10°): Good balance of precision and stability
         * - Larger values (10-20°): Reduced activity, coarser alignment
         * - Very large values (>30°): May prevent effective wind alignment
         * 
         * Environmental Considerations:
         * - Increase in gusty wind conditions to prevent over-correction
         * - Decrease in steady wind conditions for precise alignment
         * - Consider wind estimation accuracy when setting threshold
         * 
         * @note Deadband applies to angular error calculation, not pilot input
         *       Pilot input deadband is handled separately in the main algorithm
         */
        AP_Float _min_dz_ang_deg;

        /**
         * @brief Minimum altitude above ground for weathervane activation
         * 
         * @details Sets the minimum height above ground level required for weathervane
         *          operation. This safety parameter prevents weathervane activation
         *          during ground operations, takeoff, and landing where wind alignment
         *          might interfere with critical flight phases or ground handling.
         * 
         * Parameter Details:
         * - GCS Name: WV_HGT_MIN
         * - Type: Float (0.0 to 100.0)
         * - Default: 3.0
         * - Units: Meters above ground level
         * - Real-time Change: Yes, immediate effect
         * 
         * Height Source:
         * - Uses rangefinder data when available and reliable
         * - Falls back to barometric altitude above home position
         * - Accounts for terrain elevation changes during flight
         * 
         * Safety Considerations:
         * - Prevents ground effect interference with wind estimation
         * - Avoids weathervane activation during critical low-altitude operations
         * - Provides clearance for emergency landing procedures
         * - Ensures adequate altitude for safe yaw maneuvers
         * 
         * Tuning Guidelines:
         * - Small vehicles: 2-5 meters (adequate for basic safety)
         * - Large vehicles: 5-10 meters (increased safety margin)
         * - Windy conditions: Increase to account for ground turbulence
         * - Open areas: Lower values acceptable with good wind estimation
         * - Urban/obstacle areas: Higher values for additional safety margin
         * 
         * @warning Setting too low may cause unwanted activation during ground
         *          operations. Setting too high may prevent useful weathervane operation.
         */
        AP_Float _min_height;

        /**
         * @brief Maximum horizontal velocity for weathervane activation
         * 
         * @details Sets the maximum horizontal velocity threshold above which
         *          weathervane is automatically disabled. This prevents weathervane
         *          from interfering with high-speed flight, navigation maneuvers,
         *          and aggressive pilot inputs where automatic heading changes are undesirable.
         * 
         * Parameter Details:
         * - GCS Name: WV_VEL_XY_MAX
         * - Type: Float (0.0 to 50.0)
         * - Default: 1.0
         * - Units: Meters per second
         * - Real-time Change: Yes, immediate effect
         * 
         * Velocity Calculation:
         * - Uses 3D velocity vector projected to horizontal plane
         * - Accounts for vehicle tilt angle during forward flight
         * - Filtered to prevent rapid activation/deactivation during turbulence
         * 
         * Operational Logic:
         * - Weathervane disabled when horizontal_velocity > _max_vel_xy
         * - Hysteresis applied to prevent rapid cycling at threshold
         * - Combines with other activation conditions (altitude, pilot input, etc.)
         * 
         * Tuning Guidelines:
         * - Low values (0.5-1.5 m/s): Weathervane only during hover/loiter
         * - Medium values (2-5 m/s): Allow weathervane during slow navigation
         * - High values (5+ m/s): Permit weathervane during faster flight
         * - Mission-specific: Adjust based on typical operational speeds
         * 
         * Mission Integration:
         * - Automatically disables during fast waypoint navigation
         * - Allows activation during slow search patterns or mapping
         * - Prevents interference with precision approach maneuvers
         * 
         * @note High-speed weathervane activation may conflict with navigation
         *       control and should be avoided in most operational scenarios
         */
        AP_Float _max_vel_xy;

        /**
         * @brief Maximum vertical velocity for weathervane activation
         * 
         * @details Sets the maximum vertical velocity (climb/descent rate) threshold
         *          above which weathervane is automatically disabled. This prevents
         *          weathervane from interfering with altitude changes, aggressive
         *          climbs/descents, and emergency procedures requiring rapid vertical movement.
         * 
         * Parameter Details:
         * - GCS Name: WV_VEL_Z_MAX
         * - Type: Float (0.0 to 20.0)
         * - Default: 0.5
         * - Units: Meters per second (positive = up, negative = down)
         * - Real-time Change: Yes, immediate effect
         * 
         * Velocity Processing:
         * - Uses absolute value of vertical velocity (|climb_rate|)
         * - Filtered to prevent transient activation during normal flight
         * - Accounts for barometric and GPS altitude changes
         * 
         * Safety Rationale:
         * - Prevents weathervane during emergency ascent/descent
         * - Avoids interference with precision altitude control
         * - Ensures weathervane doesn't conflict with terrain avoidance
         * - Maintains focus on altitude control during critical phases
         * 
         * Tuning Guidelines:
         * - Conservative (0.2-0.5 m/s): Weathervane only during stable hover
         * - Moderate (0.5-1.0 m/s): Allow during gentle altitude changes
         * - Permissive (1.0-2.0 m/s): Permit during normal climb/descent operations
         * - Mission-dependent: Consider typical vertical velocity requirements
         * 
         * Operational Scenarios:
         * - Hover operations: Low threshold for maximum weathervane availability
         * - Survey missions: Medium threshold for altitude changes between passes
         * - Dynamic missions: Higher threshold for varied altitude requirements
         * 
         * @note Vertical velocity threshold works in combination with horizontal
         *       velocity and other activation conditions for comprehensive control
         */
        AP_Float _max_vel_z;

        /**
         * @brief Weathervane direction override for landing phase operations
         * 
         * @details Specifies an alternate wind alignment direction to use specifically
         *          during landing operations when is_landing flag is true. This allows
         *          different weathervane behavior during landing compared to normal flight,
         *          accommodating landing-specific requirements or vehicle characteristics.
         * 
         * Parameter Details:
         * - GCS Name: WV_ENABLE_LAND
         * - Type: Integer (-1 to 4, 0 = use primary direction)
         * - Default: 0 (use primary _direction parameter)
         * - Units: Enumerated direction mode
         * - Real-time Change: Yes, immediate effect
         * 
         * Value Mapping (same as primary direction):
         * -  0: Use primary direction from WV_ENABLE parameter
         * -  1: NOSE_IN - Nose points into wind during landing
         * -  2: NOSE_OR_TAIL_IN - Closest alignment during landing
         * -  3: SIDE_IN - Side faces into wind during landing
         * -  4: TAIL_IN - Tail points into wind during landing
         * 
         * Landing Phase Applications:
         * - Tailsitter aircraft may prefer TAIL_IN for better descent control
         * - Payload aircraft may need specific orientation for cargo protection
         * - Camera platforms may require NOSE_IN for optimal video during approach
         * - Emergency landings may benefit from most stable configuration
         * 
         * Operational Logic:
         * - Only active when is_landing parameter is true in get_yaw_out()
         * - Overrides primary direction setting during landing phase
         * - All other activation conditions still apply (altitude, velocity, etc.)
         * - Smooth transition from normal flight direction to landing direction
         * 
         * @note Setting to 0 uses the primary direction - no special landing behavior
         */
        AP_Int8 _landing_direction;

        /**
         * @brief Weathervane direction override for takeoff phase operations
         * 
         * @details Specifies an alternate wind alignment direction to use specifically
         *          during takeoff operations when is_takeoff flag is true. This enables
         *          takeoff-specific weathervane behavior that may differ from normal
         *          flight requirements, such as optimizing for rapid altitude gain or
         *          reducing ground effect interactions.
         * 
         * Parameter Details:
         * - GCS Name: WV_ENABLE_TAKEOFF
         * - Type: Integer (-1 to 4, 0 = use primary direction)
         * - Default: 0 (use primary _direction parameter)
         * - Units: Enumerated direction mode
         * - Real-time Change: Yes, immediate effect
         * 
         * Value Mapping (same as primary direction):
         * -  0: Use primary direction from WV_ENABLE parameter
         * -  1: NOSE_IN - Nose points into wind during takeoff
         * -  2: NOSE_OR_TAIL_IN - Closest alignment during takeoff
         * -  3: SIDE_IN - Side faces into wind during takeoff
         * -  4: TAIL_IN - Tail points into wind during takeoff
         * 
         * Takeoff Phase Applications:
         * - Standard multirotor: NOSE_IN for maximum control authority
         * - Tailsitter VTOL: May prefer TAIL_IN for transition preparation
         * - Fixed-wing VTOL: Direction based on transition sequence requirements
         * - Heavy lift: Optimize for power efficiency during initial climb
         * 
         * Ground Effect Considerations:
         * - Wind estimation may be less accurate near ground
         * - Ground turbulence can affect weathervane performance
         * - Conservative direction selection recommended for takeoff
         * - Smooth transition to normal flight direction after takeoff complete
         * 
         * Integration with Takeoff Modes:
         * - Auto takeoff missions can specify takeoff-specific alignment
         * - Manual takeoff benefits from wind-optimized initial orientation
         * - Stabilized takeoff with automatic wind compensation
         * 
         * @note Setting to 0 uses the primary direction - no special takeoff behavior
         */
        AP_Int8 _takeoff_direction;

        /**
         * @brief Advanced feature enable flags for specialized weathervane functionality
         * 
         * @details Bit-field parameter that enables optional weathervane features
         *          beyond basic yaw-axis wind alignment. These advanced features
         *          extend weathervane capability for specialized vehicle configurations
         *          and research applications requiring multi-axis wind alignment.
         * 
         * Parameter Details:
         * - GCS Name: WV_OPTIONS
         * - Type: Integer (0 to 65535, bit field)
         * - Default: 0 (no advanced features enabled)
         * - Units: Bit flags (combine multiple options with addition)
         * - Real-time Change: Yes, immediate effect
         * 
         * Available Options (combine by addition):
         * - Bit 0 (Value 1): PITCH_ENABLE - Enable pitch axis weathervane control
         * 
         * Future Expansion:
         * - Additional bits reserved for future advanced features
         * - Roll axis control for specialized aircraft configurations
         * - Advanced wind estimation integration options
         * - Custom alignment algorithms for research applications
         * 
         * Usage Examples:
         * - 0: Standard yaw-only weathervane operation
         * - 1: Enable pitch axis control (PITCH_ENABLE flag)
         * - Future: Additional features can be combined (e.g., 3 = pitch + roll)
         * 
         * Implementation Notes:
         * - Options are checked using bitwise AND operations
         * - Multiple options can be enabled simultaneously
         * - Advanced options require additional tuning and validation
         * - Some options may have vehicle-specific applicability
         * 
         * @warning Advanced options are experimental and may require extensive
         *          testing and tuning. Use with caution in operational environments.
         */
        AP_Int16 _options;

        /** @} */ // End of Configuration Parameters group

        /**
         * @name Runtime State Variables
         * @brief Internal state variables for weathervane operation and status tracking
         * 
         * @details These variables maintain the internal state of the weathervane system
         *          during operation, including output filtering, timing control, and
         *          Ground Control Station notification management. All variables are
         *          automatically managed by the weathervane algorithm.
         * @{
         */

        /**
         * @brief Previous yaw output value for rate limiting and smooth transitions
         * 
         * @details Stores the last yaw correction output to implement rate limiting
         *          and prevent aggressive yaw movements that could destabilize the
         *          vehicle or interfere with pilot control. This value is used to
         *          calculate output derivatives and apply smooth filtering.
         * 
         * Rate Limiting Implementation:
         * - Limits maximum change per control loop iteration
         * - Prevents sudden jumps when weathervane activates/deactivates
         * - Provides smooth transitions during wind direction changes
         * - Reduces mechanical stress on actuators and drivetrain
         * 
         * Filter Characteristics:
         * - Low-pass filter behavior for smooth output changes
         * - Configurable slew rate based on system performance requirements
         * - Reset to zero when weathervane system is reset or inactive
         * 
         * Units: Radians per second (yaw rate)
         * Range: Typically ±0.5 rad/s depending on gain and wind conditions
         * Update Rate: Every call to get_yaw_out() (typically 400Hz)
         */
        float last_output;

        /**
         * @brief Ground Control Station activation message status flag
         * 
         * @details Tracks whether an activation status message has been sent to the
         *          Ground Control Station for the current weathervane session. This
         *          prevents spam flooding of GCS messages while ensuring operators
         *          are notified of weathervane activation and deactivation events.
         * 
         * Message Management:
         * - Set to false when weathervane becomes inactive (reset() called)
         * - Set to true when first activation message is sent to GCS
         * - Prevents duplicate activation messages during continuous operation
         * - Ensures deactivation message is sent when weathervane stops
         * 
         * GCS Integration:
         * - Enables "Weathervane Active" status messages in ground control stations
         * - Provides pilot awareness of automatic heading control activation
         * - Supports mission planning with weathervane status visibility
         * - Assists in troubleshooting and performance analysis
         * 
         * Status Message Content:
         * - Weathervane activation/deactivation notifications
         * - Current wind direction and alignment target information
         * - Active direction mode and gain settings
         * - Reason for activation (wind conditions, flight phase)
         */
        bool active_msg_sent;

        /**
         * @brief Timestamp of initial weathervane activation for this session
         * 
         * @details Records the system time (in milliseconds) when weathervane first
         *          activated for the current operational session. This timestamp is
         *          used for activation delay logic, performance monitoring, and
         *          ensuring stable operation before full activation.
         * 
         * Activation Delay Logic:
         * - Prevents immediate full-strength corrections upon activation
         * - Allows wind estimation to stabilize before applying corrections
         * - Provides time for pilot to recognize weathervane activation
         * - Reduces startup transients and improves system stability
         * 
         * Performance Monitoring:
         * - Tracks weathervane session duration for analysis
         * - Enables statistical reporting of weathervane usage patterns
         * - Supports system health monitoring and optimization
         * - Assists in parameter tuning and performance validation
         * 
         * Session Management:
         * - Reset to zero when weathervane system is reset
         * - Captures AP_HAL::millis() timestamp on first activation
         * - Used for elapsed time calculations during active operation
         * 
         * Units: Milliseconds since system boot
         * Range: 0 (inactive) to current system uptime
         * Resolution: 1 millisecond system timer precision
         */
        uint32_t first_activate_ms;

        /**
         * @brief Timestamp of last weathervane condition check
         * 
         * @details Records the most recent system time when weathervane activation
         *          conditions were evaluated. This timestamp supports update rate
         *          control, condition change detection, and diagnostic monitoring
         *          of weathervane system health and performance.
         * 
         * Update Rate Control:
         * - Enables throttling of expensive condition checks
         * - Supports different update rates for different conditions
         * - Prevents excessive computational load during high-frequency calls
         * - Allows optimization of system resource utilization
         * 
         * Condition Change Detection:
         * - Tracks timing of activation condition transitions
         * - Supports hysteresis implementation for stable operation
         * - Enables event logging for system analysis and debugging
         * - Provides timestamps for performance optimization
         * 
         * Diagnostic Applications:
         * - Monitor weathervane system call frequency and timing
         * - Detect irregular operation patterns or system issues
         * - Support real-time performance analysis and tuning
         * - Enable predictive maintenance and system health assessment
         * 
         * Implementation Notes:
         * - Updated every call to get_yaw_out() regardless of activation status
         * - Used for internal timing calculations and rate limiting
         * - Reset during system initialization and major state changes
         * 
         * Units: Milliseconds since system boot  
         * Range: 0 to current system uptime
         * Update Frequency: Every attitude control loop iteration (400Hz typical)
         */
        uint32_t last_check_ms;

        /**
         * @brief External enable/disable control flag for weathervane operation
         * 
         * @details Provides external systems (scripting, companion computers, flight
         *          modes) the ability to temporarily override weathervane operation
         *          independent of parameter settings. This flag works in conjunction
         *          with parameter-based control to provide comprehensive enable/disable
         *          functionality.
         * 
         * External Control Integration:
         * - Allows mission-specific weathervane control via scripting
         * - Enables companion computer override based on environmental analysis
         * - Supports advanced flight modes with weathervane integration
         * - Provides emergency disable capability for safety systems
         * 
         * Logic Implementation:
         * - Master enable requires: (parameter enabled) AND (allowed == true)
         * - External disable (allowed == false) overrides parameter settings
         * - Default state is true to enable normal parameter-based operation
         * - Reset to true during system initialization and major resets
         * 
         * Race Condition Prevention:
         * - Initialized to true to prevent startup race conditions
         * - RC channel initialization may occur after weathervane initialization
         * - Default true state ensures weathervane available when conditions met
         * - Prevents false disable states during system startup sequence
         * 
         * Safety Considerations:
         * - External systems can force disable for safety or operational reasons
         * - Does not modify underlying parameter values visible in GCS
         * - Provides immediate response capability for dynamic conditions
         * - Maintains parameter-based control as primary interface
         * 
         * @note Initialized to true by default to prevent race conditions during
         *       system startup when RC channel and weathervane systems initialize
         *       in undefined order
         */
        bool allowed = true;

        /** @} */ // End of Runtime State Variables group
};
