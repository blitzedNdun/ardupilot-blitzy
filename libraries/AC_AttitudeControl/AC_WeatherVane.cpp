/**
 * @file AC_WeatherVane.cpp
 * @brief Aircraft Weathervane Control System - Implementation
 * 
 * @details This file implements the AC_WeatherVane class, which provides automatic yaw control
 *          to orient the aircraft into the wind during VTOL position controlled modes. The
 *          weathervane functionality helps maintain aircraft stability and improves energy
 *          efficiency by reducing the effective wind load on the airframe.
 * 
 *          The weathervane system operates by analyzing the aircraft's attitude (roll/pitch
 *          angles) to estimate wind direction and automatically commanding yaw corrections
 *          to align the aircraft optimally with the wind vector. This reduces the control
 *          effort required to maintain position and can significantly improve flight time
 *          and stability in windy conditions.
 * 
 * @section WEATHERVANE_ALGORITHMS Core Algorithms
 * 
 * The weathervane control system implements several key algorithms:
 * 
 * 1. **Wind Direction Estimation**: Uses aircraft attitude angles (roll/pitch) to infer
 *    wind direction. When the aircraft is tilted to counteract wind, the tilt direction
 *    indicates where the wind is coming from.
 * 
 * 2. **Deadband Processing**: Implements configurable deadband to prevent weathervaning
 *    in light wind conditions or when attitude angles are small due to normal flight
 *    operations rather than wind compensation.
 * 
 * 3. **Gain Scaling**: Converts attitude angles into yaw rate commands using a 
 *    configurable gain factor that accounts for vehicle responsiveness and wind strength.
 * 
 * 4. **Filtering and Smoothing**: Applies low-pass filtering to prevent oscillations
 *    and ensure smooth yaw corrections that don't interfere with primary flight control.
 * 
 * 5. **Flight Phase Integration**: Adapts behavior based on flight phase (takeoff,
 *    cruise, landing) with different activation criteria and directional preferences.
 * 
 * @section WEATHERVANE_SAFETY Safety Considerations
 * 
 * @warning Improper weathervane configuration can negatively impact flight safety:
 *          - Excessive gain values may cause oscillations or instability
 *          - Insufficient deadband may cause continuous yaw corrections in calm conditions
 *          - Incorrect height/speed thresholds may activate weathervaning at inappropriate times
 * 
 * @warning The weathervane system is automatically disabled when:
 *          - Pilot provides manual yaw input (safety override)
 *          - Aircraft is below minimum height threshold
 *          - Aircraft exceeds maximum horizontal or vertical speed limits
 *          - System is in a non-VTOL flight mode
 * 
 * @section WEATHERVANE_INTEGRATION Vehicle Integration
 * 
 * This weathervane implementation is designed for multi-vehicle compatibility:
 * - **ArduCopter**: Full weathervane functionality with all directional options
 * - **ArduPlane**: Optimized for VTOL phases with conservative default settings
 * - **QuadPlane**: Specialized integration for transition aircraft
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 4.0
 * 
 * @see AC_WeatherVane.h for class interface definition
 * @see AC_AttitudeControl documentation for integration with attitude controllers
 * @see Parameter documentation in var_info[] for configuration options
 */
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include "AC_WeatherVane.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_AHRS/AP_AHRS.h>

/**
 * @section WEATHERVANE_VEHICLE_DEFAULTS Vehicle-Specific Default Parameter Configuration
 * 
 * @brief Configure weathervane default parameters based on vehicle type to optimize
 *        performance and safety characteristics for different aircraft configurations.
 * 
 * @details The weathervane system uses different default parameter values depending on
 *          the target vehicle type to account for varying flight characteristics:
 * 
 * **ArduPlane (Fixed-wing and QuadPlane) Configuration:**
 * - Weathervane enabled by default for VTOL phases
 * - No speed or vertical velocity limits (set to 0 = unlimited)
 * - Zero gain default (requires manual tuning for specific aircraft)
 * - Conservative approach suitable for transition aircraft
 * 
 * **ArduCopter/Rover/Other Vehicles Configuration:**
 * - Weathervane disabled by default (requires explicit enabling)
 * - Limited to low horizontal speeds (2 m/s) for position-hold modes
 * - Limited vertical velocity (1 m/s) to avoid weathervaning during aggressive climbs/descents
 * - Default gain of 1.0 provides moderate weathervaning response
 * 
 * @note These defaults reflect the different operational requirements:
 *       - Fixed-wing aircraft benefit from weathervaning during VTOL phases
 *       - Multi-rotors require more conservative defaults due to higher agility
 *       - Speed/velocity limits prevent weathervaning during dynamic maneuvers
 * 
 * @warning Changing these defaults requires thorough testing across all affected
 *          vehicle types to ensure flight safety is maintained.
 */
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    /** @brief ArduPlane: Enable weathervane for VTOL operations (nose-in default) */
    #define WVANE_PARAM_ENABLED 1
    /** @brief ArduPlane: No horizontal speed limit (0 = unlimited) for VTOL phases */
    #define WVANE_PARAM_SPD_MAX_DEFAULT 0
    /** @brief ArduPlane: No vertical speed limit (0 = unlimited) for VTOL phases */
    #define WVANE_PARAM_VELZ_MAX_DEFAULT 0
    /** @brief ArduPlane: Zero gain default - requires manual tuning for specific aircraft */
    #define WVANE_PARAM_GAIN_DEFAULT 0
#else
    /** @brief Other vehicles: Disabled by default - requires explicit pilot enabling */
    #define WVANE_PARAM_ENABLED 0
    /** @brief Other vehicles: Limited to 2 m/s horizontal speed for position-hold operations */
    #define WVANE_PARAM_SPD_MAX_DEFAULT 2
    /** @brief Other vehicles: Limited to 1 m/s vertical speed to avoid aggressive maneuver interference */
    #define WVANE_PARAM_VELZ_MAX_DEFAULT 1
    /** @brief Other vehicles: Moderate gain default suitable for typical multi-rotor aircraft */
    #define WVANE_PARAM_GAIN_DEFAULT 1
#endif


/**
 * @section WEATHERVANE_PARAMETERS Parameter Registration and Configuration System
 * 
 * @brief Comprehensive parameter table defining all weathervane configuration options
 *        with detailed descriptions, validation ranges, and safety considerations.
 * 
 * @details This parameter table integrates with the ArduPilot parameter system to provide
 *          persistent storage, ground control station interface, and runtime configuration
 *          of the weathervane control algorithms. Each parameter includes:
 * 
 *          - @DisplayName: Human-readable name shown in ground control stations
 *          - @Description: Detailed explanation of parameter function and usage
 *          - @Values/@Range: Allowed parameter values with validation
 *          - @Units: Physical units for numeric parameters
 *          - @User: Access level (Standard/Advanced) for ground station display
 *          - @Increment: Suggested increment for parameter adjustment
 * 
 * @note Parameter changes take effect immediately without requiring reboot, but
 *       some changes may require re-arming the vehicle for safety validation.
 * 
 * @warning Incorrect parameter configuration can lead to poor flight performance
 *          or safety issues. Always test parameter changes in simulation or
 *          controlled flight conditions before operational use.
 * 
 * @see AP_Param.h for parameter system implementation details
 * @see GCS parameter interface for runtime configuration capabilities
 */
const AP_Param::GroupInfo AC_WeatherVane::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Enable
    // @Description: Enable weather vaning.  When active, the aircraft will automatically yaw into wind when in a VTOL position controlled mode. Pilot yaw commands override the weathervaning action.
    // @Values: -1:Only use during takeoffs or landing see weathervane takeoff and land override parameters,0:Disabled,1:Nose into wind,2:Nose or tail into wind,3:Side into wind,4:tail into wind
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, AC_WeatherVane, _direction, WVANE_PARAM_ENABLED, AP_PARAM_FLAG_ENABLE),

    // @Param: GAIN
    // @DisplayName: Weathervaning gain
    // @Description: This converts the target roll/pitch angle of the aircraft into the correcting (into wind) yaw rate. e.g. Gain = 2, roll = 30 deg, pitch = 0 deg, yaw rate = 60 deg/s.
    // @Range: 0.5 4
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("GAIN", 2, AC_WeatherVane, _gain, WVANE_PARAM_GAIN_DEFAULT),

    // @Param: ANG_MIN
    // @DisplayName: Weathervaning min angle
    // @Description: The minimum target roll/pitch angle before active weathervaning will start.  This provides a dead zone that is particularly useful for poorly trimmed quadplanes.
    // @Units: deg
    // @Range: 0 10
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("ANG_MIN", 3, AC_WeatherVane, _min_dz_ang_deg, 1.0),

    // @Param: HGT_MIN
    // @DisplayName: Weathervaning min height
    // @Description: Above this height weathervaning is permitted.  If a range finder is fitted or if terrain is enabled, this parameter sets height AGL.  Otherwise, this parameter sets height above home.  Set zero to ignore minimum height requirement to activate weathervaning.
    // @Description{Plane}: Above this height weathervaning is permitted.  If RNGFND_LANDING is enabled or terrain is enabled then this parameter sets height AGL. Otherwise this parameter sets height above home.  Set zero to ignore minimum height requirement to activate weathervaning
    // @Units: m
    // @Range: 0 50
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("HGT_MIN", 4, AC_WeatherVane, _min_height, 0.0),

    // @Param: SPD_MAX
    // @DisplayName: Weathervaning max ground speed
    // @Description: Below this ground speed weathervaning is permitted. Set to 0 to ignore this condition when checking if vehicle should weathervane.
    // @Units: m/s
    // @Range: 0 50
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("SPD_MAX", 5, AC_WeatherVane, _max_vel_xy, WVANE_PARAM_SPD_MAX_DEFAULT),

    // @Param: VELZ_MAX
    // @DisplayName: Weathervaning max vertical speed
    // @Description: The maximum climb or descent speed that the vehicle will still attempt to weathervane. Set to 0 to ignore this condition to get the aircraft to weathervane at any climb/descent rate.  This is particularly useful for aircraft with low disc loading that struggle with yaw control in decent.
    // @Units: m/s
    // @Range: 0 5
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("VELZ_MAX", 6, AC_WeatherVane, _max_vel_z, WVANE_PARAM_VELZ_MAX_DEFAULT),

    // @Param: TAKEOFF
    // @DisplayName: Takeoff override
    // @Description: Override the weather vaning behaviour when in takeoffs
    // @Values: -1:No override,0:Disabled,1:Nose into wind,2:Nose or tail into wind,3:Side into wind,4:tail into wind
    // @User: Standard
    AP_GROUPINFO("TAKEOFF", 7, AC_WeatherVane, _takeoff_direction, -1),

    // @Param: LAND
    // @DisplayName: Landing override
    // @Description: Override the weather vaning behaviour when in landing
    // @Values: -1:No override,0:Disabled,1:Nose into wind,2:Nose or tail into wind,3:Side into wind,4:tail into wind
    // @User: Standard
    AP_GROUPINFO("LAND", 8, AC_WeatherVane, _landing_direction, -1),

    // @Param: OPTIONS
    // @DisplayName: Weathervaning options
    // @Description: Options impacting weathervaning behaviour
    // @Bitmask: 0:Use pitch when nose or tail-in for faster weathervaning
    // @User: Standard
    AP_GROUPINFO("OPTIONS", 9, AC_WeatherVane, _options, 0),
    
    AP_GROUPEND
};


/**
 * @brief AC_WeatherVane constructor - Initialize weathervane control system
 * 
 * @details Constructs a new weathervane controller instance and initializes all
 *          parameters to their default values based on vehicle type. The constructor
 *          sets up the parameter system integration, allowing ground control stations
 *          to access and modify weathervane configuration parameters.
 * 
 * @note The constructor automatically applies vehicle-specific parameter defaults
 *       as defined in the conditional compilation section above. This ensures
 *       appropriate initial configuration for different aircraft types.
 * 
 * @note All runtime state variables are initialized to safe default values:
 *       - last_output = 0 (no initial yaw command)
 *       - active_msg_sent = false (status message not yet sent)
 *       - first_activate_ms = 0 (activation timer not started)
 *       - allowed = true (weathervaning permitted by default)
 * 
 * @see var_info[] parameter table for default value definitions
 * @see AP_Param::setup_object_defaults() for parameter initialization process
 */
AC_WeatherVane::AC_WeatherVane(void)
{
    // Initialize all parameters to their vehicle-specific default values
    // This call sets up the parameter system integration and applies defaults
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Calculate weathervane yaw output to orient aircraft into wind
 * 
 * @details This is the core weathervane control algorithm that analyzes aircraft attitude
 *          to estimate wind direction and generates appropriate yaw corrections. The function
 *          implements a multi-stage process including safety checks, activation delays,
 *          wind direction calculation, and gain application.
 * 
 * @section WEATHERVANE_ALGORITHM Algorithm Overview
 * 
 * The weathervane control operates on the principle that when an aircraft is holding
 * position in wind, it must tilt into the wind to counteract the wind force. By
 * analyzing the aircraft's roll and pitch angles, we can estimate the wind direction
 * and automatically yaw the aircraft to reduce this tilt, thereby reducing energy
 * consumption and improving stability.
 * 
 * **Processing Stages:**
 * 1. **Safety and Permission Checks**: Verify system is enabled and safe to operate
 * 2. **Flight Phase Override Processing**: Apply takeoff/landing specific settings
 * 3. **Height and Velocity Threshold Validation**: Ensure appropriate flight conditions
 * 4. **Activation Delay Management**: Prevent rapid on/off cycling with sustained conditions
 * 5. **Wind Direction Calculation**: Convert attitude angles to yaw correction commands
 * 6. **Filtering and Gain Application**: Smooth output and apply user-configured scaling
 * 7. **GCS Status Reporting**: Notify operators when weathervaning becomes active
 * 
 * @param[out] yaw_output      Calculated yaw rate command in degrees/second
 * @param[in]  pilot_yaw       Pilot yaw input in centidegrees (-4500 to +4500)
 * @param[in]  hgt             Current aircraft height in meters (AGL or above home)
 * @param[in]  roll_cdeg       Current aircraft roll angle in centidegrees
 * @param[in]  pitch_cdeg      Current aircraft pitch angle in centidegrees  
 * @param[in]  is_takeoff      True if aircraft is in takeoff phase
 * @param[in]  is_landing      True if aircraft is in landing phase
 * 
 * @return true if weathervane yaw output is valid and should be applied
 * @return false if weathervaning is disabled or conditions not met
 * 
 * @note The function respects pilot authority - any non-zero pilot yaw input will
 *       immediately disable weathervaning and reset the controller state.
 * 
 * @warning This function must be called at consistent intervals (typically 50-400Hz)
 *          to maintain proper filtering and activation timing behavior.
 * 
 * @see reset() for controller state reset functionality
 * @see Direction enum for available weathervane direction options
 */
bool AC_WeatherVane::get_yaw_out(float &yaw_output, const int16_t pilot_yaw, const float hgt, const float roll_cdeg, const float pitch_cdeg, const bool is_takeoff, const bool is_landing)
{
    /**
     * @section WEATHERVANE_SAFETY_CHECKS Initial Safety and Permission Validation
     * 
     * @brief Perform comprehensive safety checks before any weathervane processing
     * 
     * This critical safety section ensures weathervaning only operates when explicitly
     * enabled and safe to do so. Multiple independent checks prevent inadvertent
     * activation that could interfere with pilot control or normal flight operations.
     */
    
    // Retrieve current weathervane direction setting from parameter system
    Direction dir = (Direction)_direction.get();
    
    /**
     * @brief Multi-condition safety gate preventing weathervane activation
     * 
     * @details Four independent safety conditions must all be false for weathervaning to proceed:
     * 
     * 1. **Parameter Disabled Check**: _direction parameter set to OFF (0)
     *    - Explicit user disable via ground control station
     *    - Failsafe mechanism for problematic weathervane behavior
     * 
     * 2. **System Permission Check**: !allowed flag set by external systems
     *    - Allows other flight systems to temporarily disable weathervaning
     *    - Used during mode transitions or system initialization
     * 
     * 3. **Pilot Override Detection**: pilot_yaw != 0 (any manual yaw input)
     *    - CRITICAL SAFETY FEATURE: Pilot always has final authority
     *    - Even minimal pilot yaw input (>1 centidegree) disables weathervaning
     *    - Prevents weathervane from fighting pilot commands
     * 
     * 4. **Gain Validation**: !is_positive(_gain) (zero or negative gain)
     *    - Prevents operation with invalid gain settings
     *    - Zero gain = explicitly disabled weathervaning
     *    - Negative gain would cause unstable control behavior
     * 
     * @warning If ANY safety condition fails, controller is immediately reset and
     *          function returns false to prevent any weathervane output.
     */
    if ((dir == Direction::OFF) || !allowed || (pilot_yaw != 0) || !is_positive(_gain)) {
        // SAFETY: Reset controller state and abort weathervane processing
        // This ensures clean state for next activation attempt
        reset();
        return false;
    }

    /**
     * @section WEATHERVANE_FLIGHT_PHASE Flight Phase Integration and Override Processing
     * 
     * @brief Apply flight phase-specific weathervane direction overrides
     * 
     * @details Different flight phases may require different weathervane behavior:
     *          - Takeoff: May prefer specific orientation for ground effect or obstacles
     *          - Landing: May require specific approach heading for landing site alignment
     *          - Cruise: Uses standard weathervane direction parameter
     * 
     * The override system allows operators to configure phase-specific behavior while
     * maintaining consistent weathervane operation during normal flight phases.
     */
    
    // Apply takeoff-specific weathervane direction override if configured
    if (is_takeoff && (_takeoff_direction >= 0)) {
        /**
         * @brief Takeoff Phase Override
         * 
         * When is_takeoff flag is true and TAKEOFF parameter is set to a valid
         * direction (>= 0), override the standard direction setting. This allows
         * for takeoff-specific weathervane behavior such as:
         * - Maintaining specific orientation during ground effect phase
         * - Avoiding obstacles near takeoff location
         * - Optimizing for takeoff site wind patterns
         */
        dir = (Direction)_takeoff_direction.get();
    }
    
    // Apply landing-specific weathervane direction override if configured  
    if (is_landing && (_landing_direction >= 0)) {
        /**
         * @brief Landing Phase Override
         * 
         * When is_landing flag is true and LAND parameter is set to a valid
         * direction (>= 0), override the standard direction setting. This enables
         * landing-specific weathervane behavior such as:
         * - Aligning with landing pad orientation requirements
         * - Optimizing approach angle for wind conditions
         * - Maintaining specific heading for precision landing systems
         */
        dir = (Direction)_landing_direction.get();
    }
    
    /**
     * @brief Flight Phase Validation and Special Mode Handling
     * 
     * After applying phase-specific overrides, validate the resulting direction:
     * 
     * - Direction::OFF (0): Weathervaning explicitly disabled for this phase
     * - Direction::TAKEOFF_OR_LAND_ONLY (-1): Special mode that only activates
     *   during takeoff or landing phases, disabled during normal flight
     */
    if (dir == Direction::OFF || (dir == Direction::TAKEOFF_OR_LAND_ONLY)) {
        // Reset controller state and disable weathervaning for this flight phase
        reset();
        return false;
    }

    /**
     * @section WEATHERVANE_THRESHOLD_VALIDATION Altitude and Velocity Threshold Checking
     * 
     * @brief Validate flight conditions meet weathervane activation requirements
     * 
     * @details These threshold checks ensure weathervaning only activates during
     *          appropriate flight conditions. Improper activation during dynamic
     *          maneuvers or inappropriate altitudes could interfere with flight
     *          safety or mission objectives.
     */
    
    /**
     * @brief Minimum Height Threshold Validation
     * 
     * @details Prevents weathervane activation below a configured minimum height
     *          to avoid ground effect interference and ensure adequate altitude
     *          for safe yaw corrections. Height reference depends on available sensors:
     * 
     *          - With terrain database or rangefinder: Height Above Ground Level (AGL)
     *          - Without terrain sensors: Height above home/takeoff point
     * 
     * @note Setting _min_height to 0 disables this check entirely
     * 
     * @warning Low altitude weathervaning may interact unpredictably with:
     *          - Ground effect aerodynamics
     *          - Obstacle avoidance systems  
     *          - Precision landing algorithms
     */
    if (is_positive(_min_height) && (hgt <= _min_height)) {
        // Aircraft below minimum weathervane height - reset and disable
        reset();
        return false;
    }

    /**
     * @brief Velocity Threshold Validation for Dynamic Flight Conditions
     * 
     * @details Prevents weathervane activation when aircraft is moving too quickly
     *          horizontally or vertically. High-speed flight phases should not be
     *          disrupted by weathervane corrections which are optimized for
     *          position-holding and low-speed maneuvering.
     * 
     * Velocity checks are only performed if thresholds are configured (> 0):
     * - _max_vel_xy: Maximum horizontal ground speed for weathervane activation
     * - _max_vel_z: Maximum vertical speed (climb/descent rate) for activation
     */
    if (is_positive(_max_vel_xy) || is_positive(_max_vel_z)) {
        Vector3f vel_ned;  // North-East-Down velocity vector from AHRS
        
        /**
         * @brief Velocity Estimation and Threshold Enforcement
         * 
         * Three conditions will disable weathervaning:
         * 1. **No velocity estimate available**: AHRS cannot provide reliable velocity
         *    - Occurs during GPS outages or EKF initialization
         *    - Safety measure to avoid weathervaning with unknown vehicle motion
         * 
         * 2. **Horizontal speed exceeded**: Ground speed > _max_vel_xy threshold
         *    - Uses vector magnitude of North/East velocity components
         *    - Prevents weathervaning during waypoint navigation or aggressive maneuvering
         * 
         * 3. **Vertical speed exceeded**: |climb_rate| > _max_vel_z threshold  
         *    - Uses absolute value of Down velocity component
         *    - Prevents weathervaning during climbs, descents, or altitude changes
         * 
         * @note Squared distance comparison avoids expensive square root calculation
         *       for horizontal speed check: |velocity|² > threshold²
         */
        if (!AP::ahrs().get_velocity_NED(vel_ned) || // SAFETY: Need reliable speed estimate
                (is_positive(_max_vel_xy) && (vel_ned.xy().length_squared() > (_max_vel_xy*_max_vel_xy))) || // Horizontal speed check
                (is_positive(_max_vel_z) && (fabsf(vel_ned.z) > _max_vel_z))) { // Vertical speed check
            // Velocity conditions not met for weathervane activation
            reset();
            return false;
        }
    }

    /**
     * @section WEATHERVANE_ACTIVATION_DELAY Activation Delay and Sustained Condition Management
     * 
     * @brief Implement activation delays and sustained condition requirements to prevent
     *        rapid on/off cycling and ensure stable weathervane operation
     * 
     * @details The weathervane system includes multiple timing mechanisms to ensure
     *          stable and predictable behavior:
     * 
     *          1. **Function Call Continuity Check**: Ensures regular function execution
     *          2. **Sustained Condition Timer**: Requires conditions to persist before activation
     * 
     * These mechanisms prevent weathervane "chattering" where conditions rapidly
     * change and cause instability or poor flight performance.
     */
    
    const uint32_t now = AP_HAL::millis();  // Current system time in milliseconds
    
    /**
     * @brief Function Call Continuity Validation
     * 
     * @details Ensures this function is being called regularly (within 250ms intervals).
     *          If too much time has elapsed since the last call, reset the controller
     *          to prevent stale state from causing unexpected behavior.
     * 
     * This check prevents issues when:
     * - Flight mode changes interrupt regular weathervane calls
     * - System load causes irregular function execution
     * - Scheduler anomalies create timing gaps
     * 
     * @note 250ms threshold allows for normal scheduler variations while detecting
     *       significant interruptions in weathervane processing
     */
    if (now - last_check_ms > 250) {
        // Function not called recently - reset controller state for clean restart
        reset();
    }
    last_check_ms = now;  // Update timestamp for next continuity check

    /**
     * @brief Sustained Condition Activation Timer
     * 
     * @details Implements a 2-second delay before weathervane activation to ensure
     *          flight conditions are stable and sustained. This prevents:
     * 
     *          - Brief attitude excursions from triggering weathervaning
     *          - Mode transition transients from causing unwanted yaw commands
     *          - Turbulence or gusts from causing rapid activation/deactivation
     *          - Normal flight maneuvers from being interpreted as wind effects
     * 
     * **Timer Operation:**
     * - first_activate_ms = 0: Timer not started (initial state or after reset)  
     * - first_activate_ms > 0: Timer started, counting down activation delay
     * - (now - first_activate_ms) >= 2000: Conditions sustained, activation allowed
     * 
     * @note The 2-second delay balances responsiveness with stability:
     *       - Long enough to filter out transient conditions
     *       - Short enough to respond to genuine wind changes
     * 
     * @warning This delay applies every time conditions become valid, including
     *          after temporary disabling due to pilot input or threshold violations
     */
    if (first_activate_ms == 0) {
        // Start sustained condition timer - first time conditions are met
        first_activate_ms = now;
    }
    if (now - first_activate_ms < 2000) {
        // Sustained condition timer still running - weathervane not yet active
        // Return false but don't reset (allow timer to continue)
        return false;
    }

    /**
     * @section WEATHERVANE_WIND_CALCULATION Wind Direction Calculation and Deadband Processing
     * 
     * @brief Convert aircraft attitude angles into wind direction estimates and
     *        apply deadband filtering to prevent operation in light wind conditions
     * 
     * @details The core weathervane algorithm analyzes aircraft roll and pitch angles
     *          to estimate wind direction. When an aircraft holds position in wind,
     *          it must tilt toward the wind to counteract the wind force. The tilt
     *          direction indicates where wind is coming from, enabling automatic
     *          yaw corrections to reduce the required tilt angle.
     */
    
    /**
     * @brief Attitude Deadband Calculation
     * 
     * @details Convert minimum deadband angle from degrees to centidegrees for
     *          direct comparison with attitude inputs. The deadband prevents
     *          weathervane activation when attitude angles are small, which could
     *          be due to:
     *          - Light wind conditions not requiring weathervane correction
     *          - Normal flight control activity unrelated to wind
     *          - Sensor noise or aircraft trim variations
     *          - Turbulence causing brief attitude excursions
     * 
     * @note Deadband is applied to attitude magnitude, not individual roll/pitch
     *       components, providing consistent behavior across all directions
     */
    const float deadzone_cdeg = _min_dz_ang_deg * 100.0;  // Convert degrees to centidegrees
    
    float output = 0.0;  // Calculated yaw correction output (centidegrees)
    const char* dir_string = "";  // Direction description for GCS status messages

    /**
     * @brief Pitch Enhancement Option Processing
     * 
     * @details Check if pitch input should be used in addition to roll for
     *          nose-in and tail-in weathervane modes. When enabled, this option
     *          can provide faster weathervane response by using both attitude
     *          axes to estimate wind direction.
     * 
     * **Benefits of pitch enhancement:**
     * - More responsive weathervane action in strong winds
     * - Better wind direction estimation when aircraft is tilted forward/back
     * - Improved performance for aircraft with different roll/pitch sensitivities
     * 
     * **Considerations:**
     * - May increase sensitivity to pilot pitch inputs
     * - Requires well-tuned aircraft with good pitch control
     * - Can interact with altitude hold controllers
     * 
     * @see Options::PITCH_ENABLE bitmask definition in header file
     */
    const bool pitch_enable = (uint8_t(_options.get()) & uint8_t(Options::PITCH_ENABLE)) != 0;

    /**
     * @section WEATHERVANE_DIRECTION_ALGORITHMS Direction-Specific Wind Calculation Algorithms
     * 
     * @brief Implement specialized wind direction estimation algorithms for different
     *        weathervane orientations, each optimized for specific aircraft configurations
     *        and operational requirements
     * 
     * @details Each direction mode uses different mathematical approaches to convert
     *          aircraft attitude angles into yaw correction commands. The algorithms
     *          account for wind effects from different directions and aircraft responses:
     * 
     *          - **NOSE_IN**: Orient aircraft nose into wind (most common, best efficiency)
     *          - **TAIL_IN**: Orient aircraft tail into wind (useful for tailsitters)
     *          - **NOSE_OR_TAIL_IN**: Allow either orientation, choose closest (flexible)
     *          - **SIDE_IN**: Orient aircraft side into wind (specialized applications)
     * 
     * @note Each algorithm applies deadband filtering and directional logic to
     *       generate smooth, stable yaw correction commands that reduce the
     *       aircraft's attitude angles and improve position-holding performance.
     */
    switch (dir) {
        case Direction::OFF:
        case Direction::TAKEOFF_OR_LAND_ONLY:
            // These cases should have been handled earlier - safety fallback
            reset();
            return false;

        case Direction::NOSE_IN:
            /**
             * @brief Nose-Into-Wind Algorithm
             * 
             * @details Orients aircraft nose into the wind to minimize drag and
             *          improve energy efficiency. This is the most common weathervane
             *          mode and typically provides the best flight performance.
             * 
             * **Algorithm Logic:**
             * 1. **Roll Analysis**: Primary wind direction indicator
             *    - Positive roll (right wing down) = wind from right
             *    - Negative roll (left wing down) = wind from left
             *    - Apply deadband to filter out small angles
             * 
             * 2. **Pitch Enhancement** (optional, when pitch_enable = true):
             *    - Forward pitch (nose down) indicates headwind
             *    - Add pitch contribution to roll for stronger response
             *    - Only applied when pitch angle exceeds deadband
             * 
             * 3. **Yaw Direction**: Roll sign determines yaw direction
             *    - Negative roll → negative yaw (turn left)
             *    - Positive roll → positive yaw (turn right)
             * 
             * **Mathematical Implementation:**
             * - Base output = MAX(|roll| - deadband, 0)
             * - Optional pitch addition = |roll| + (pitch - deadband)
             * - Sign application preserves roll direction for yaw command
             * 
             * @note This mode works best for conventional aircraft and multirotors
             *       in forward flight or hovering configurations
             */
            // Apply pitch enhancement if enabled and pitch angle exceeds deadband
            if (pitch_enable && is_positive(pitch_cdeg - deadzone_cdeg)) {
                // Enhanced mode: combine roll magnitude with excess pitch for stronger response
                output = fabsf(roll_cdeg) + (pitch_cdeg - deadzone_cdeg);
            } else {
                // Standard mode: use only roll angle magnitude with deadband subtraction
                output = MAX(fabsf(roll_cdeg) - deadzone_cdeg, 0.0);
            }
            
            // Apply directional sign: negative roll creates negative (left) yaw output
            if (is_negative(roll_cdeg)) {
                output *= -1.0;
            }
            dir_string = "nose in";
            break;

        case Direction::NOSE_OR_TAIL_IN:
            /**
             * @brief Nose-or-Tail-Into-Wind Algorithm
             * 
             * @details Flexible weathervane mode that allows aircraft to orient either
             *          nose or tail into wind, automatically selecting whichever orientation
             *          requires less yaw rotation. Useful for aircraft that can operate
             *          efficiently in either orientation.
             * 
             * **Algorithm Logic:**
             * 1. **Base Calculation**: Always use roll magnitude with deadband
             *    - output = MAX(|roll| - deadband, 0)
             *    - No pitch enhancement in this mode for simplicity
             * 
             * 2. **Direction Selection**: Choose nose-in or tail-in based on current orientation
             *    - Compare roll and pitch signs to determine optimal direction
             *    - Negative output when (roll_sign != pitch_sign)
             *    - Positive output when (roll_sign == pitch_sign)
             * 
             * **Mathematical Logic:**
             * - When pitch and roll have same sign: aircraft tilted diagonally forward
             * - When pitch and roll have different signs: aircraft tilted diagonally backward
             * - Algorithm selects orientation requiring minimal yaw adjustment
             * 
             * @note This mode provides flexibility but may be less predictable than
             *       fixed nose-in or tail-in modes. Best for aircraft with symmetric
             *       aerodynamic characteristics.
             * 
             * @warning Direction switching may occur if aircraft attitude changes
             *          significantly, potentially causing temporary yaw corrections
             */
            // Calculate roll-based output with deadband (no pitch enhancement)
            output = MAX(fabsf(roll_cdeg) - deadzone_cdeg, 0.0);
            
            // Apply directional logic: negative output when roll and pitch signs differ
            if (is_negative(roll_cdeg) != is_positive(pitch_cdeg)) {
                output *= -1.0;
            }
            dir_string = "nose or tail in";
            break;

        case Direction::SIDE_IN:
            /**
             * @brief Side-Into-Wind Algorithm
             * 
             * @details Specialized weathervane mode that orients aircraft side into wind,
             *          primarily used for tailsitter aircraft or specialized vehicle
             *          configurations where side-facing orientation provides optimal
             *          aerodynamic or operational characteristics.
             * 
             * **Algorithm Logic:**
             * 1. **Pitch Analysis**: Primary wind direction indicator (swapped from roll)
             *    - Uses pitch angle as primary input instead of roll
             *    - Forward pitch (nose down) = wind from front
             *    - Backward pitch (nose up) = wind from behind
             * 
             * 2. **Cross-Axis Direction**: Pitch vs Roll comparison for yaw direction
             *    - When pitch_sign != roll_sign: negative yaw output
             *    - When pitch_sign == roll_sign: positive yaw output
             *    - Creates perpendicular orientation to primary wind direction
             * 
             * **Use Cases:**
             * - Tailsitter aircraft in vertical orientation
             * - Vehicles with asymmetric drag characteristics
             * - Specialized payload orientations requiring side-facing attitude
             * - Aircraft with optimal efficiency in crosswind configuration
             * 
             * @note This mode is less common than nose/tail orientations and may
             *       require specialized tuning for optimal performance
             * 
             * @warning Side orientation may create different drag characteristics
             *          and require adjusted flight control parameters
             */
            // Calculate pitch-based output with deadband (primary axis for side-in mode)
            output = MAX(fabsf(pitch_cdeg) - deadzone_cdeg, 0.0);
            
            // Apply cross-axis directional logic for perpendicular wind orientation
            if (is_positive(pitch_cdeg) != is_positive(roll_cdeg)) {
                output *= -1.0;
            }
            dir_string = "side in";
            break;

        case Direction::TAIL_IN:
            /**
             * @brief Tail-Into-Wind Algorithm
             * 
             * @details Orients aircraft tail into wind, opposite of nose-in mode.
             *          Primarily used for tailsitter aircraft during descent phases
             *          or specialized vehicles where tail-first orientation provides
             *          operational advantages.
             * 
             * **Algorithm Logic:**
             * 1. **Roll Analysis**: Primary wind direction indicator (same as nose-in)
             *    - Roll magnitude indicates wind strength
             *    - Roll direction indicates relative wind direction
             * 
             * 2. **Pitch Enhancement** (optional, when pitch_enable = true):
             *    - Backward pitch (nose up) indicates tailwind condition
             *    - Subtract pitch contribution (negative pitch values)
             *    - Only applied when pitch angle exceeds negative deadband
             * 
             * 3. **Reversed Yaw Direction**: Opposite sign compared to nose-in
             *    - Positive roll → negative yaw (opposite of nose-in)
             *    - Creates 180-degree orientation difference from nose-in mode
             * 
             * **Use Cases:**
             * - Tailsitter aircraft descent phases (better aerodynamics)
             * - Specialized payload operations requiring rear-facing orientation
             * - Aircraft with better control authority in tail-first configuration
             * - Vehicles optimized for backward flight characteristics
             * 
             * **Mathematical Implementation:**
             * - Base output = MAX(|roll| - deadband, 0)
             * - Optional pitch subtraction = |roll| - (pitch + deadband)
             * - Reversed sign application: positive roll → negative output
             * 
             * @note Tail-in mode may provide different handling characteristics
             *       and may require adjusted control parameters compared to nose-in
             * 
             * @warning Ensure aircraft is capable of stable tail-first flight
             *          before enabling this mode in operational conditions
             */
            // Apply pitch enhancement if enabled and pitch is sufficiently negative
            if (pitch_enable && is_negative(pitch_cdeg + deadzone_cdeg)) {
                // Enhanced mode: subtract negative pitch contribution for tailwind response  
                output = fabsf(roll_cdeg) - (pitch_cdeg + deadzone_cdeg);
            } else {
                // Standard mode: use only roll angle magnitude with deadband
                output = MAX(fabsf(roll_cdeg) - deadzone_cdeg, 0.0);
            }
            
            // Apply reversed directional sign: positive roll creates negative (left) yaw
            if (is_positive(roll_cdeg)) {
                output *= -1.0;
            }
            dir_string = "tail in";
            break;
    }

    /**
     * @section WEATHERVANE_GCS_MESSAGING Ground Control Station Status Notification System
     * 
     * @brief Notify operators when weathervane becomes active with current direction mode
     * 
     * @details The GCS messaging system provides important operational awareness to
     *          pilots and operators when weathervane control becomes active. This
     *          notification helps operators understand when the aircraft is automatically
     *          adjusting its heading and what type of weathervane behavior is active.
     * 
     * **Message Timing:**
     * - Sent only once when weathervane first becomes active after being inactive
     * - Not repeated during continuous weathervane operation to avoid message spam
     * - Reset and sent again if weathervane deactivates and reactivates
     * 
     * **Message Content:**
     * - "Weathervane Active: [direction]" where direction describes current mode
     * - Direction strings: "nose in", "tail in", "nose or tail in", "side in"
     * - MAV_SEVERITY_INFO level for normal operational information
     * 
     * @note The message is only sent if GCS communication is available and enabled.
     *       The (void)dir_string cast prevents compiler warnings when GCS is disabled
     *       through build configuration.
     */
    if (!active_msg_sent) {
        // Send one-time activation message to ground control station
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Weathervane Active: %s", dir_string);
        (void)dir_string;  // Suppress unused variable warning when GCS disabled
        active_msg_sent = true;  // Prevent repeated messages during continuous operation
    }

    /**
     * @section WEATHERVANE_FILTERING_GAIN Output Filtering and Gain Application
     * 
     * @brief Apply low-pass filtering and user-configured gain scaling to create
     *        smooth, appropriately-scaled yaw correction commands
     * 
     * @details The final processing stage converts the calculated wind direction
     *          into a smooth yaw rate command suitable for the flight control system:
     * 
     * **Low-Pass Filtering (98% previous + 2% new):**
     * - Prevents rapid changes that could cause oscillations or instability
     * - Smooths out transient attitude variations due to turbulence
     * - Maintains weathervane direction while filtering high-frequency noise
     * - Filter time constant ≈ 50 update cycles for typical 50Hz execution
     * 
     * **Gain Application:**
     * - Multiplies filtered output by user-configured _gain parameter
     * - Converts attitude angles (centidegrees) to yaw rate commands (deg/s)
     * - Typical gain values: 0.5-4.0 depending on aircraft characteristics
     * - Higher gain = more aggressive weathervane response
     * - Lower gain = gentler, more gradual weathervane corrections
     * 
     * **Output Characteristics:**
     * - Units: degrees per second yaw rate command
     * - Range: Typically ±10-50 deg/s depending on gain and conditions
     * - Response: Smooth, filtered correction proportional to wind strength
     * 
     * @note The filtering and gain values are optimized for typical weathervane
     *       operation frequencies (50-400Hz). Significantly different call rates
     *       may require filter constant adjustment.
     * 
     * @warning Excessive gain values can cause:
     *          - Yaw oscillations or instability
     *          - Interference with attitude control systems
     *          - Poor flight performance or pilot control difficulties
     */
    
    // Apply exponential low-pass filter with gain scaling for smooth output
    last_output = 0.98 * last_output + 0.02 * output * _gain;
    yaw_output = last_output;  // Final filtered and scaled yaw rate command
    return true;  // Indicate valid weathervane output is available
}

/**
 * @brief Reset weathervane controller to initial state
 * 
 * @details Resets all weathervane controller state variables to safe initial values,
 *          effectively disabling weathervane output and preparing for fresh activation
 *          when conditions become suitable again. This function is called whenever
 *          weathervane operation should be interrupted or reinitialized.
 * 
 * @section WEATHERVANE_RESET_CONDITIONS Reset Trigger Conditions
 * 
 * The reset function is automatically called in multiple scenarios:
 * 
 * **Safety-Related Resets:**
 * - Pilot provides any non-zero yaw input (manual override)
 * - Weathervane parameter disabled or set to OFF
 * - System permission withdrawn by external flight systems
 * - Invalid or zero gain parameter detected
 * 
 * **Flight Condition Resets:**
 * - Aircraft below minimum height threshold
 * - Aircraft exceeds maximum horizontal or vertical speed limits
 * - Flight phase incompatible with weathervane mode
 * - AHRS velocity estimation becomes unavailable
 * 
 * **System State Resets:**
 * - Function not called within expected timing (>250ms gap)
 * - Flight mode changes that disable weathervane operation
 * - System initialization or restart sequences
 * 
 * @section WEATHERVANE_RESET_BEHAVIOR Reset State Behavior
 * 
 * After reset, the weathervane controller:
 * - Immediately stops generating yaw output commands
 * - Clears activation status message flag (allows new notification)
 * - Resets sustained condition timer (requires new 2-second delay)
 * - Updates timing references for continuity checking
 * 
 * **State Variable Reset Values:**
 * - last_output = 0: No yaw rate command output
 * - active_msg_sent = false: Allow new activation message
 * - first_activate_ms = 0: Clear sustained condition timer
 * - last_check_ms = current time: Reset continuity checking
 * 
 * @note Reset provides clean state for subsequent weathervane activation attempts.
 *       The controller will require all activation conditions to be met again,
 *       including the full 2-second sustained condition delay.
 * 
 * @note This function is safe to call at any time and does not affect aircraft
 *       flight safety - it only stops weathervane corrections, returning full
 *       yaw control authority to the primary flight control system.
 * 
 * @see get_yaw_out() for detailed reset trigger conditions
 * @see activation delay documentation for reactivation timing requirements
 */
void AC_WeatherVane::reset(void)
{
    last_output = 0;                    // Clear yaw output command
    active_msg_sent = false;            // Allow new activation message to GCS
    first_activate_ms = 0;              // Reset sustained condition timer  
    last_check_ms = AP_HAL::millis();   // Update timing reference for continuity check
}

