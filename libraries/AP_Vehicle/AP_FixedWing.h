#pragma once

#include <AP_Param/AP_Param.h>

/**
 * @file AP_FixedWing.h
 * @brief Common parameters and data structures for fixed wing aircraft
 * 
 * This file defines the core parameters and structures used by all fixed wing
 * vehicle types including conventional planes, flying wings, and VTOL aircraft.
 * These parameters control throttle management, airspeed envelope, attitude limits,
 * and safety systems critical for safe fixed wing operation.
 * 
 * @note All throttle parameters use percentage values (0-100) unless otherwise specified
 * @note Airspeed parameters use m/s units and must maintain proper envelope relationships
 * 
 * Source: /libraries/AP_Vehicle/AP_FixedWing.h
 */

/**
 * @brief Common parameters for fixed wing aircraft control and safety systems
 * 
 * @details This structure contains all essential parameters for fixed wing flight
 *          control including throttle management, airspeed envelope definition,
 *          attitude limits, and safety features. Parameters are organized by
 *          functional area to facilitate tuning and configuration.
 * 
 * The structure supports multiple vehicle configurations:
 * - Conventional fixed wing aircraft
 * - Flying wing configurations  
 * - VTOL aircraft in forward flight mode
 * - Gliders with motor assistance
 * 
 * @warning Improper configuration of these parameters can result in loss of control,
 *          stall conditions, or structural damage. Always validate parameter ranges
 *          and relationships before flight operations.
 * 
 * @see AC_AttitudeControl for attitude control implementation
 * @see AP_TECS for Total Energy Control System integration
 * @see Parameter tuning guide at ardupilot.org/plane/docs/parameters
 */
struct AP_FixedWing {
    
    // ========================================================================
    // THROTTLE CONTROL PARAMETERS
    // ========================================================================
    
    /**
     * @brief Minimum throttle setting for normal flight operations
     * 
     * @details Sets the lower limit for throttle output during normal flight modes.
     *          This parameter prevents the throttle from going below a safe minimum
     *          that could cause engine flameout or insufficient control authority.
     *          
     * Range: 0-100 (percentage)
     * Units: Percent
     * Default: Typically 0-10%
     * 
     * @param throttle_min Minimum throttle percentage (0-100)
     * 
     * @note For electric aircraft, this prevents motor stalling at low throttle
     * @note For combustion engines, this maintains idle RPM for reliability  
     * @warning Setting too high reduces gliding efficiency and increases fuel consumption
     * @warning Setting too low may cause engine flameout in combustion engines
     * 
     * @see throttle_max for maximum throttle limit
     * @see throttle_cruise for cruise throttle setting
     */
    AP_Int8 throttle_min;
    
    /**
     * @brief Maximum throttle setting for normal flight operations
     * 
     * @details Sets the upper limit for throttle output during normal flight modes.
     *          This parameter can be used to limit maximum power for noise reduction,
     *          battery conservation, or structural load limiting.
     *          
     * Range: 0-100 (percentage)
     * Units: Percent  
     * Default: Typically 75-100%
     * 
     * @param throttle_max Maximum throttle percentage (0-100)
     * 
     * @note Does not affect takeoff throttle limits - see takeoff_throttle_max
     * @note Manual mode can override this limit for emergency situations
     * @warning Setting below cruise throttle will limit climb performance
     * @warning Must be greater than throttle_min and throttle_cruise
     * 
     * @see takeoff_throttle_max for takeoff-specific throttle limit
     * @see throttle_cruise for normal cruise power setting
     */
    AP_Int8 throttle_max;
    
    /**
     * @brief Throttle slew rate limiting for smooth power transitions
     * 
     * @details Controls the maximum rate of throttle change to prevent abrupt
     *          power transitions that could cause loss of control or engine stress.
     *          Higher values allow faster throttle response but may cause instability.
     *          
     * Range: 0-127 (percentage points per second)
     * Units: Percent/second
     * Default: Typically 20-100%/sec
     * 
     * @param throttle_slewrate Maximum throttle change rate (%/sec)
     * 
     * @note Value of 0 disables rate limiting (not recommended)
     * @note Faster aircraft typically require higher slew rates
     * @warning Too low values cause sluggish throttle response in turbulence
     * @warning Too high values can cause PID oscillations and control instability
     * 
     * @see AC_AttitudeControl for pitch/throttle coordination
     */
    AP_Int8 throttle_slewrate;
    
    /**
     * @brief Cruise throttle setting for level flight at cruise airspeed
     * 
     * @details Defines the throttle setting that maintains level flight at the
     *          configured cruise airspeed in calm conditions. Used by automatic
     *          flight modes for initial throttle estimates and TECS tuning.
     *          
     * Range: 0-100 (percentage)
     * Units: Percent
     * Default: Typically 45-75%
     * 
     * @param throttle_cruise Cruise throttle percentage (0-100)
     * 
     * @note Should be determined through flight testing at expected flight weights
     * @note Must be between throttle_min and throttle_max
     * @note Used as baseline for TECS (Total Energy Control System) calculations
     * @warning Incorrect setting affects climb/descent performance and airspeed control
     * 
     * @see airspeed_cruise for target cruise airspeed
     * @see AP_TECS for total energy control system implementation
     */
    AP_Int8 throttle_cruise;
    
    /**
     * @brief Maximum throttle allowed during takeoff sequence
     * 
     * @details Sets the upper throttle limit specifically for takeoff operations.
     *          Can be set higher than normal throttle_max to provide extra power
     *          for obstacle clearance and initial climb performance.
     *          
     * Range: 0-100 (percentage)
     * Units: Percent
     * Default: Typically 100%
     * 
     * @param takeoff_throttle_max Maximum takeoff throttle percentage (0-100)
     * 
     * @note Only active during takeoff flight stage
     * @note Automatically transitions to normal throttle_max after takeoff complete
     * @warning Extended use at maximum power may cause engine overheating
     * @warning Should not exceed manufacturer's maximum continuous power rating
     * 
     * @see FlightStage::TAKEOFF for takeoff stage definition
     * @see takeoff_throttle_max_t for time-limited maximum power
     */
    AP_Int8 takeoff_throttle_max;
    
    /**
     * @brief Minimum throttle during takeoff sequence for safety
     * 
     * @details Sets the lower throttle limit during takeoff to ensure adequate
     *          power is available for obstacle avoidance and go-around procedures.
     *          Prevents accidental throttle reduction during critical takeoff phase.
     *          
     * Range: 0-100 (percentage)
     * Units: Percent
     * Default: Typically 10-30%
     * 
     * @param takeoff_throttle_min Minimum takeoff throttle percentage (0-100)
     * 
     * @note Only active during takeoff flight stage
     * @note Should be higher than normal throttle_min for safety margin
     * @warning Setting too high may prevent abort procedures requiring idle throttle
     * 
     * @see FlightStage::TAKEOFF for takeoff stage definition
     * @see takeoff_throttle_idle for ground idle setting
     */
    AP_Int8 takeoff_throttle_min;
    
    /**
     * @brief Idle throttle setting for ground operations and taxi
     * 
     * @details Defines the throttle setting used during ground operations,
     *          taxi, and when the aircraft is armed but not in flight.
     *          Maintains engine operation while minimizing thrust.
     *          
     * Range: 0-100 (percentage)  
     * Units: Percent
     * Default: Typically 0-15%
     * 
     * @param takeoff_throttle_idle Idle throttle percentage (0-100)
     * 
     * @note Used during pre-takeoff ground operations
     * @note For electric motors, can typically be set to 0
     * @note For combustion engines, should maintain stable idle RPM
     * @warning Setting too high may cause uncontrolled ground movement
     * @warning Setting too low may cause engine stall in combustion aircraft
     * 
     * @see takeoff_throttle_min for airborne minimum throttle
     */
    AP_Int8 takeoff_throttle_idle;
    
    /**
     * @brief Takeoff configuration options bitfield
     * 
     * @details Configures various takeoff behavior options through bitfield flags.
     *          Allows customization of takeoff sequence behavior for different
     *          aircraft types and operational requirements.
     *          
     * Range: 0-2147483647 (32-bit bitfield)
     * Units: Bitfield flags
     * Default: 0 (all options disabled)
     * 
     * @param takeoff_options Bitfield of TakeoffOption flags
     * 
     * @note See TakeoffOption enum for available flag definitions
     * @note Multiple options can be combined using bitwise OR operations
     * 
     * @see TakeoffOption enum for specific option descriptions
     * @see takeoff_throttle_max for related throttle behavior
     */
    AP_Int32 takeoff_options;
    
    // ========================================================================
    // AIRSPEED ENVELOPE PARAMETERS
    // ========================================================================
    
    /**
     * @brief Minimum safe airspeed for normal flight operations
     * 
     * @details Defines the minimum airspeed that the aircraft will attempt to
     *          maintain during autonomous flight. This is a critical safety
     *          parameter that must be set well above stall speed to provide
     *          adequate stall margin in all flight conditions.
     *          
     * Range: 0-32767 (m/s * 100)
     * Units: m/s (stored as cm/s, divide by 100 for display)
     * Default: Typically 1.2-1.5 × stall speed
     * 
     * @param airspeed_min Minimum airspeed in m/s × 100
     * 
     * @note Must be significantly above airspeed_stall to provide safety margin
     * @note Used by airspeed controller to prevent dangerous low speeds
     * @note Should account for turbulence and wind shear conditions
     * @warning Setting too close to stall speed risks unrecoverable stall conditions
     * @warning Must be validated through flight testing at maximum expected weight
     * 
     * @see airspeed_stall for stall speed reference
     * @see stall_prevention for stall protection features
     * @see AP_Airspeed for airspeed sensor implementation
     */
    AP_Int16 airspeed_min;
    
    /**
     * @brief Maximum safe airspeed for normal flight operations  
     * 
     * @details Defines the maximum airspeed that the aircraft will attempt to
     *          maintain during autonomous flight. This limit protects against
     *          structural damage from excessive dynamic pressure and provides
     *          handling margins at high speeds.
     *          
     * Range: 0-32767 (m/s * 100)
     * Units: m/s (stored as cm/s, divide by 100 for display)
     * Default: Typically 0.7-0.8 × never exceed speed (VNE)
     * 
     * @param airspeed_max Maximum airspeed in m/s × 100
     * 
     * @note Must be well below aircraft never exceed speed (VNE)
     * @note Should consider structural limits and flutter margins
     * @note Emergency modes may briefly exceed this limit
     * @warning Exceeding structural limits can cause catastrophic failure
     * @warning Must account for increased loads during maneuvering flight
     * 
     * @see airspeed_cruise for normal operating speed
     * @see pitch_limit_min for dive angle restrictions
     */
    AP_Int16 airspeed_max;
    
    /**
     * @brief Target cruise airspeed for efficient flight operations
     * 
     * @details Defines the target airspeed for normal cruise flight operations.
     *          This speed should provide the best compromise between efficiency,
     *          range, and handling characteristics for the specific aircraft.
     *          
     * Range: 0.0-655.35 (m/s)
     * Units: m/s  
     * Default: Typically between airspeed_min and airspeed_max
     * 
     * @param airspeed_cruise Cruise airspeed in m/s
     * 
     * @note Should be optimized for best lift/drag ratio or maximum range
     * @note Must be between airspeed_min and airspeed_max
     * @note Used as target speed for AUTO and CRUISE flight modes
     * @note Affects throttle_cruise tuning and TECS parameters
     * 
     * @see throttle_cruise for associated power setting
     * @see AP_TECS for cruise speed control implementation  
     * @see Flight performance tuning guide for optimization procedures
     */
    AP_Float airspeed_cruise;
    
    /**
     * @brief Stall speed reference for safety calculations
     * 
     * @details Defines the stall speed of the aircraft in current configuration.
     *          This is a critical reference parameter used by stall prevention
     *          systems and airspeed envelope protection. Must be determined
     *          through careful flight testing.
     *          
     * Range: 0.0-655.35 (m/s)
     * Units: m/s
     * Default: Must be determined through flight testing
     * 
     * @param airspeed_stall Stall speed in m/s
     * 
     * @note Should be measured at maximum expected flight weight
     * @note Power-off stall speed in landing configuration
     * @note Critical for stall prevention and minimum airspeed calculations
     * @warning Incorrect stall speed setting compromises all safety systems
     * @warning Must be validated through flight testing, not estimated
     * 
     * @see airspeed_min for minimum operating speed relationship
     * @see stall_prevention for stall protection implementation
     * @see Stall testing procedures in flight test documentation
     */
    AP_Float airspeed_stall;
    
    /**
     * @brief Minimum groundspeed threshold for navigation accuracy
     * 
     * @details Sets the minimum groundspeed required for accurate GPS navigation
     *          and waypoint tracking. Below this speed, GPS heading becomes
     *          unreliable and navigation errors increase significantly.
     *          
     * Range: 0.0-655.35 (m/s)
     * Units: m/s
     * Default: Typically 2-5 m/s
     * 
     * @param min_groundspeed Minimum groundspeed in m/s
     * 
     * @note GPS heading accuracy degrades rapidly below ~3 m/s
     * @note Used by navigation system to determine valid GPS heading
     * @note Affects waypoint switching logic and course corrections
     * @note Should account for typical wind conditions at operating location
     * 
     * @see AP_GPS for GPS implementation details
     * @see Navigation tuning guide for GPS heading considerations
     */
    AP_Float min_groundspeed;
    
    // ========================================================================
    // SAFETY AND PROTECTION SYSTEMS
    // ========================================================================
    
    /**
     * @brief Enable crash detection and automatic recovery systems
     * 
     * @details Enables automatic detection of crash conditions based on attitude,
     *          acceleration, and airspeed data. When a crash is detected, the
     *          system can automatically disarm motors and activate emergency
     *          procedures to minimize damage.
     *          
     * Range: 0-127 (0=disabled, 1=enabled)
     * Units: Boolean (0 or 1)
     * Default: 0 (disabled)
     * 
     * @param crash_detection_enable Crash detection enable flag
     * 
     * @note Requires properly calibrated IMU and airspeed sensor
     * @note May cause false triggers in very aggressive aerobatic flight
     * @note Automatically disarms motors when crash detected
     * @warning False crash detection can cause unexpected motor shutdown
     * @warning Should be thoroughly tested before use in critical operations
     * 
     * @see AP_Vehicle crash detection implementation
     * @see Safety system configuration guide
     */
    AP_Int8  crash_detection_enable;
    
    // ========================================================================
    // ATTITUDE LIMIT PARAMETERS  
    // ========================================================================
    
    /**
     * @brief Maximum bank angle limit for automatic flight modes
     * 
     * @details Sets the maximum bank angle that the aircraft will use during
     *          automatic flight modes including AUTO, LOITER, and RTL. This
     *          limit protects against excessive bank angles that could cause
     *          loss of altitude or structural stress.
     *          
     * Range: 0.0-180.0 (degrees)
     * Units: Degrees
     * Default: Typically 45-60 degrees
     * 
     * @param roll_limit Maximum bank angle in degrees
     * 
     * @note Applied in automatic flight modes only - manual modes not affected
     * @note Higher values allow tighter turns but increase stall risk
     * @note Should consider aircraft structural limits and handling characteristics
     * @warning Excessive bank angles increase stall speed and reduce lift
     * @warning Values >60° significantly increase stall risk and altitude loss
     * 
     * @see pitch_limit_max and pitch_limit_min for pitch angle limits  
     * @see Turn rate and bank angle relationship in flight dynamics documentation
     */
    AP_Float roll_limit;
    
    /**
     * @brief Maximum pitch up angle limit for climb operations
     * 
     * @details Sets the maximum nose-up pitch angle allowed during climb
     *          operations in automatic flight modes. This limit prevents
     *          excessive pitch angles that could cause stall conditions
     *          or loss of forward airspeed.
     *          
     * Range: 0.0-90.0 (degrees)  
     * Units: Degrees
     * Default: Typically 20-35 degrees
     * 
     * @param pitch_limit_max Maximum pitch up angle in degrees
     * 
     * @note Critical for preventing stall during climb operations
     * @note Should allow adequate climb performance while maintaining safety margin
     * @note Affects maximum climb rate and obstacle clearance capability
     * @warning Excessive pitch angles can cause immediate stall conditions
     * @warning Must maintain adequate airspeed margin during maximum pitch climbs
     * 
     * @see pitch_limit_min for dive angle limits
     * @see airspeed_min for maintaining safe speeds during climbs
     * @see Climb performance optimization in tuning documentation
     */
    AP_Float pitch_limit_max;
    
    /**
     * @brief Maximum pitch down angle limit for descent operations
     * 
     * @details Sets the maximum nose-down pitch angle allowed during descent
     *          operations in automatic flight modes. This limit prevents
     *          excessive dive angles that could lead to structural overspeed
     *          or loss of control.
     *          
     * Range: -90.0-0.0 (degrees, negative values for nose down)
     * Units: Degrees  
     * Default: Typically -25 to -45 degrees
     * 
     * @param pitch_limit_min Maximum pitch down angle in degrees (negative)
     * 
     * @note Prevents excessive dive angles and airspeed buildup
     * @note Should allow adequate descent rates while maintaining control
     * @note Critical for preventing overspeed conditions in steep descents
     * @warning Excessive dive angles can quickly exceed maximum airspeed limits
     * @warning Must consider recovery altitude required from maximum dive angle
     * 
     * @see pitch_limit_max for climb angle limits
     * @see airspeed_max for maximum safe airspeed
     * @see Descent planning considerations in flight operations documentation
     */
    AP_Float pitch_limit_min;
    
    // ========================================================================
    // AUTOTUNE PARAMETERS
    // ========================================================================
    
    /**
     * @brief Autotune aggressiveness level for automated tuning
     * 
     * @details Controls the aggressiveness of the autotune system when
     *          automatically adjusting PID controller parameters. Higher
     *          values result in more aggressive tuning that may provide
     *          better performance but with reduced stability margins.
     *          
     * Range: 0-127 (tuning aggressiveness level)
     * Units: Level (dimensionless)
     * Default: Typically 6-8
     * 
     * @param autotune_level Autotune aggressiveness level
     * 
     * @note Level 1 = most conservative, Level 10 = most aggressive
     * @note Higher levels suitable for racing/aerobatic aircraft
     * @note Lower levels recommended for first flights and cargo aircraft
     * @note Affects convergence speed and final tuning parameters
     * 
     * @see autotune_options for additional autotune configuration
     * @see Autotune procedures in tuning documentation
     */
    AP_Int8  autotune_level;
    
    /**
     * @brief Autotune behavior options bitfield
     * 
     * @details Configures various autotune behavior options through bitfield
     *          flags. Allows customization of the autotune process for
     *          different aircraft characteristics and pilot preferences.
     *          
     * Range: 0-2147483647 (32-bit bitfield)
     * Units: Bitfield flags
     * Default: 0 (default behavior)
     * 
     * @param autotune_options Bitfield of autotune option flags  
     * 
     * @note Multiple options can be combined using bitwise OR operations
     * @note Consult autotune documentation for available option flags
     * @note Some options may be aircraft-type specific
     * 
     * @see autotune_level for tuning aggressiveness control
     * @see Advanced autotune configuration in tuning guide
     */
    AP_Int32 autotune_options;
    
    // ========================================================================
    // FLIGHT PROTECTION SYSTEMS
    // ========================================================================
    
    /**
     * @brief Stall prevention system enable and configuration
     * 
     * @details Enables automatic stall prevention system that monitors angle
     *          of attack and airspeed to prevent stall conditions. When
     *          approaching stall, the system can reduce elevator authority
     *          or add power to maintain safe flight conditions.
     *          
     * Range: 0-127 (0=disabled, 1=enabled, other values for options)
     * Units: Configuration value
     * Default: 0 (disabled)
     * 
     * @param stall_prevention Stall prevention system configuration
     * 
     * @note Requires accurate airspeed sensor and proper airspeed_stall setting
     * @note May override pilot inputs when stall conditions detected
     * @note Critical safety system for preventing unrecoverable stalls
     * @warning Requires proper calibration of airspeed_stall parameter
     * @warning May interfere with intentional aerobatic maneuvers if enabled
     * 
     * @see airspeed_stall for stall speed reference
     * @see airspeed_min for minimum speed relationship
     * @see Stall prevention system configuration guide
     */
    AP_Int8  stall_prevention;
    
    // ========================================================================
    // NAVIGATION PARAMETERS
    // ========================================================================
    
    /**
     * @brief Default loiter radius for holding patterns and navigation
     * 
     * @details Sets the default radius for loiter patterns, holding patterns,
     *          and other circular navigation maneuvers. This radius affects
     *          the turn rate and bank angle required for circular flight.
     *          
     * Range: 0-32767 (meters)
     * Units: Meters
     * Default: Typically 50-200 meters depending on aircraft size
     * 
     * @param loiter_radius Default loiter radius in meters
     * 
     * @note Larger radius = gentler turns, lower bank angles
     * @note Should be appropriate for aircraft size and performance
     * @note Affects waypoint loiter behavior and missed approach patterns
     * @note Can be overridden by specific mission commands
     * 
     * @see roll_limit for maximum bank angle relationship
     * @see Navigation and loiter pattern configuration guide
     */
    AP_Int16 loiter_radius;
    
    /**
     * @brief Time limit for maximum takeoff throttle usage
     * 
     * @details Maximum time duration that takeoff_throttle_max can be used
     *          continuously before reverting to normal throttle_max limits.
     *          This protects the engine/motor from overheating during
     *          extended high-power operations.
     *          
     * Range: 0.0-655.35 (seconds)
     * Units: Seconds
     * Default: Typically 10-60 seconds
     * 
     * @param takeoff_throttle_max_t Maximum time for high power takeoff throttle
     * 
     * @note Prevents engine/motor overheating from extended maximum power
     * @note Automatically reduces to throttle_max after time limit expires
     * @note Value of 0 disables time limiting (not recommended)
     * @warning Extended maximum power operation may damage engine/motor
     * @warning Should be set according to manufacturer specifications
     * 
     * @see takeoff_throttle_max for related maximum power setting
     * @see Engine/motor specifications for continuous power limits
     */
    AP_Float takeoff_throttle_max_t;

    // ========================================================================
    // RANGEFINDER STATE STRUCTURE
    // ========================================================================
    
    /**
     * @brief Rangefinder sensor state tracking and validation structure
     * 
     * @details Maintains the current state and validity tracking for rangefinder
     *          sensors used in terrain following, landing detection, and obstacle
     *          avoidance. This structure provides sensor health monitoring and
     *          historical data for sensor fusion algorithms.
     * 
     * The rangefinder state tracking provides:
     * - Real-time sensor validity indication
     * - Historical data for trend analysis  
     * - Automatic sensor validation and error detection
     * - Integration with terrain following systems
     * 
     * @note This structure is typically managed internally by the rangefinder subsystem
     * @note Sensor validity flags prevent use of invalid data in flight control
     * @note Height estimates are corrected for aircraft attitude and sensor mounting
     * 
     * @see AP_RangeFinder for rangefinder sensor implementation
     * @see Terrain following configuration guide
     */
    struct Rangefinder_State {
        /**
         * @brief Indicates if rangefinder reading is within valid measurement range
         * 
         * @details Flag indicating whether the current rangefinder measurement
         *          is within the sensor's specified minimum and maximum range
         *          limits. False indicates the target is too close, too far,
         *          or the sensor is malfunctioning.
         * 
         * @note Updated at sensor measurement rate (typically 10-50Hz)
         * @note False readings should not be used for navigation or control
         */
        bool in_range:1;
        
        /**
         * @brief Indicates if an initial valid reading has been obtained
         * 
         * @details Flag indicating whether the rangefinder has successfully
         *          obtained at least one valid measurement since system startup.
         *          Used to initialize baseline measurements and detect sensor
         *          presence during system initialization.
         * 
         * @note Set to true after first valid measurement received
         * @note Used to prevent use of uninitialized sensor data
         */
        bool have_initial_reading:1;
        
        /**
         * @brief Indicates if rangefinder is actively being used for navigation
         * 
         * @details Flag indicating whether the rangefinder data is currently
         *          being used by navigation algorithms for terrain following,
         *          landing detection, or altitude control. When false, sensor
         *          data is available but not being used for flight control.
         * 
         * @note Controlled by flight mode and terrain following settings
         * @note Can be disabled due to sensor health issues or flight conditions
         */
        bool in_use:1;
        
        /**
         * @brief Initial rangefinder measurement for reference calculations
         * 
         * @details Stores the first valid rangefinder measurement obtained
         *          after system initialization. Used as a reference point
         *          for relative altitude calculations and terrain following
         *          baseline establishment.
         * 
         * Units: Meters
         * 
         * @note Captured during system initialization or first valid reading
         * @note Used for relative terrain following calculations
         */
        float initial_range;
        
        /**
         * @brief Current attitude correction factor for rangefinder measurements
         * 
         * @details Correction factor applied to rangefinder measurements to
         *          compensate for aircraft attitude (roll/pitch angles).
         *          Converts slant range measurements to vertical distance
         *          for accurate altitude determination.
         * 
         * Units: Dimensionless correction factor
         * 
         * @note Calculated from current aircraft attitude (roll/pitch)
         * @note Applied as: vertical_distance = measured_range × correction
         * @note Updated at attitude control loop rate (typically 50-400Hz)
         */
        float correction;
        
        /**
         * @brief Initial attitude correction factor established at startup
         * 
         * @details Attitude correction factor that was active when the
         *          initial_range measurement was taken. Used to maintain
         *          consistent reference calculations throughout the flight
         *          when aircraft attitude changes.
         * 
         * Units: Dimensionless correction factor
         * 
         * @note Frozen at time of initial_range measurement
         * @note Ensures consistent terrain following reference
         */
        float initial_correction;
        
        /**
         * @brief Last stable attitude correction factor for smoothing
         * 
         * @details Stores the most recent stable attitude correction factor
         *          for use in smoothing algorithms and to prevent rapid
         *          corrections during temporary attitude disturbances or
         *          sensor noise conditions.
         * 
         * Units: Dimensionless correction factor
         * 
         * @note Updated only when correction values are stable
         * @note Used for smoothing rapid attitude changes
         */
        float last_stable_correction;
        
        /**
         * @brief Timestamp of last correction calculation update
         * 
         * @details System timestamp (in milliseconds) when the attitude
         *          correction factors were last updated. Used for timeout
         *          detection and to ensure correction data freshness.
         * 
         * Units: Milliseconds (system uptime)
         * 
         * @note Updated at attitude calculation rate
         * @note Used to detect stale correction data
         */
        uint32_t last_correction_time_ms;
        
        /**
         * @brief Counter for consecutive valid in-range measurements
         * 
         * @details Counts the number of consecutive rangefinder measurements
         *          that have been within valid range. Used for sensor
         *          validation and to prevent single erroneous readings
         *          from affecting navigation calculations.
         * 
         * Units: Count of consecutive valid readings
         * 
         * @note Reset to 0 when invalid reading received
         * @note Used to implement measurement validation hysteresis
         */
        uint8_t in_range_count;
        
        /**
         * @brief Calculated height estimate above terrain
         * 
         * @details Estimated height above terrain calculated from rangefinder
         *          measurements with attitude corrections and filtering applied.
         *          This is the primary output used by terrain following and
         *          altitude control systems.
         * 
         * Units: Meters above terrain
         * 
         * @note Includes attitude correction and filtering
         * @note Primary value used for terrain following control
         * @note May differ from raw sensor reading due to corrections
         */
        float height_estimate;
        
        /**
         * @brief Previous rangefinder distance measurement for comparison
         * 
         * @details Stores the previous valid rangefinder distance measurement
         *          for rate of change calculations, spike detection, and
         *          measurement validation. Used to detect rapid changes that
         *          may indicate sensor errors or actual terrain variations.
         * 
         * Units: Meters
         * 
         * @note Updated with each new valid measurement
         * @note Used for rate limiting and spike detection algorithms
         */
        float last_distance;
    };

    // ========================================================================
    // FLIGHT STAGE ENUMERATION
    // ========================================================================
    
    /**
     * @brief Aircraft flight stage definitions for mode-specific behavior
     * 
     * @details Defines the major flight stages that determine aircraft behavior,
     *          parameter limits, and safety responses. Each stage has specific
     *          handling characteristics and may override normal parameter limits
     *          for operational safety and efficiency.
     * 
     * Flight stages affect:
     * - Throttle limit enforcement (takeoff vs normal vs landing)
     * - Navigation behavior and waypoint handling
     * - Safety system responses and failsafe actions
     * - Sensor fusion and state estimation priorities
     * 
     * @note Flight stage transitions are managed automatically by flight modes
     * @note Some parameters only apply during specific flight stages
     * @note Manual override may be limited during certain critical stages
     * 
     * @see takeoff_throttle_max for stage-specific throttle limits
     * @see Flight mode documentation for stage transition logic
     */
    enum class FlightStage {
        /**
         * @brief Takeoff flight stage - initial climb and obstacle clearance
         * 
         * @details Active during takeoff sequence from ground until reaching
         *          safe altitude and airspeed. During this stage, special
         *          throttle limits and navigation behaviors apply to ensure
         *          safe departure and obstacle clearance.
         * 
         * Stage characteristics:
         * - takeoff_throttle_max and takeoff_throttle_min limits active
         * - Pitch and roll limits may be modified for obstacle clearance
         * - Navigation focuses on runway heading and initial climb
         * - Enhanced stall protection due to low airspeed operations
         * 
         * @note Transition to NORMAL occurs at configured altitude/airspeed
         * @note Critical stage where manual override may be restricted
         * @note Failsafe responses prioritize immediate climb performance
         */
        TAKEOFF       = 1,
        
        /**
         * @brief VTOL transition stage - vertical to forward flight conversion
         * 
         * @details Active during VTOL aircraft transition between vertical
         *          and forward flight modes. Special handling required for
         *          motor transitions, control surface effectiveness, and
         *          airspeed management during transition phases.
         * 
         * Stage characteristics:
         * - Special motor mixing and control surface scheduling
         * - Modified stall protection for transition airspeeds  
         * - Enhanced attitude control during transition maneuvers
         * - Airspeed management for control surface effectiveness
         * 
         * @note Only applicable to VTOL-capable aircraft configurations
         * @note Requires careful coordination of multiple control systems
         * @note Critical stage with specific abort procedures
         */
        VTOL          = 2,
        
        /**
         * @brief Normal cruise flight stage - standard flight operations
         * 
         * @details Standard flight stage for normal cruise, navigation, and
         *          maneuvering operations. All standard parameter limits and
         *          normal flight control behaviors are active during this stage.
         * 
         * Stage characteristics:  
         * - Normal throttle_min and throttle_max limits apply
         * - Standard navigation and waypoint following behavior
         * - Full attitude and airspeed envelope available
         * - Normal failsafe and safety system responses
         * 
         * @note Default stage for most autonomous flight operations
         * @note Represents normal operational flight envelope
         * @note Most flight testing and tuning performed in this stage
         */
        NORMAL        = 3,
        
        /**
         * @brief Landing approach and touchdown stage
         * 
         * @details Active during approach, flare, and landing sequence.
         *          Special handling for low-speed operations, ground effect,
         *          and touchdown procedures. Enhanced safety monitoring for
         *          approach stability and landing performance.
         * 
         * Stage characteristics:
         * - Modified airspeed limits for approach speeds
         * - Enhanced ground proximity and terrain following
         * - Special throttle management for approach and flare
         * - Landing detection and ground handling procedures
         * 
         * @note Critical stage requiring precise control and monitoring
         * @note Automatic disarm sequences typically active
         * @note Enhanced safety monitoring for approach stability
         */
        LAND          = 4,
        
        /**
         * @brief Aborted landing - go-around and missed approach procedures
         * 
         * @details Active when a landing approach must be aborted due to
         *          unsafe conditions, obstacle detection, or pilot command.
         *          Requires immediate transition from landing configuration
         *          to climb performance for safe go-around execution.
         * 
         * Stage characteristics:
         * - Maximum climb performance and obstacle clearance priority
         * - Rapid configuration changes from landing to climb setup
         * - Enhanced terrain and obstacle avoidance monitoring
         * - Automatic transition to appropriate navigation waypoint
         * 
         * @note Emergency procedure requiring immediate response
         * @note May override normal parameter limits for safety
         * @note Automatic transition to NORMAL stage after successful abort
         */
        ABORT_LANDING = 7
    };

    // ========================================================================
    // TAKEOFF OPTIONS ENUMERATION
    // ========================================================================
    
    /**
     * @brief Takeoff configuration option flags for behavioral customization
     * 
     * @details Bitfield enumeration defining specific takeoff behavior options
     *          that can be enabled through the takeoff_options parameter.
     *          Multiple options can be combined using bitwise OR operations
     *          to customize takeoff behavior for specific aircraft and operational requirements.
     * 
     * Usage examples:
     * @code
     * // Enable throttle range option only
     * takeoff_options.set(static_cast<int32_t>(TakeoffOption::THROTTLE_RANGE));
     * 
     * // Enable multiple options (when more are defined)
     * takeoff_options.set(static_cast<int32_t>(TakeoffOption::THROTTLE_RANGE) | 
     *                    static_cast<int32_t>(TakeoffOption::OTHER_OPTION));
     * @endcode
     * 
     * @note Options are implemented as bitfield flags for efficient storage
     * @note Multiple options can be combined in the takeoff_options parameter
     * @note New options can be added without breaking existing configurations
     * 
     * @see takeoff_options parameter for implementation
     * @see Takeoff configuration guide for detailed option descriptions
     */
    enum class TakeoffOption {
        /**
         * @brief Throttle range control during takeoff sequence
         * 
         * @details Controls how throttle limits are applied during takeoff:
         * 
         * **Unset (bit = 0): Maximum throttle mode**
         * - takeoff_throttle_max is used as absolute maximum throttle
         * - Provides maximum available power for obstacle clearance
         * - Recommended for short runways or obstacle-rich environments
         * - May cause rapid acceleration and require careful pitch control
         * 
         * **Set (bit = 1): Throttle range mode**  
         * - Throttle operates within takeoff_throttle_min to takeoff_throttle_max range
         * - Allows gradual throttle application and smoother acceleration
         * - Better for noise-sensitive operations or pilot training
         * - May require longer takeoff distances
         * 
         * Operational considerations:
         * - Maximum throttle mode: Faster acceleration, shorter ground roll
         * - Range mode: Smoother operation, more gradual acceleration
         * - Choice depends on runway length, obstacles, and operational requirements
         * 
         * @note Default behavior (unset) provides maximum takeoff performance
         * @note Set this option for gentler, more controllable takeoff acceleration
         * @warning Range mode may increase takeoff distance requirements
         * 
         * @see takeoff_throttle_max for maximum throttle limit
         * @see takeoff_throttle_min for minimum throttle limit  
         * @see Takeoff performance calculations in flight planning documentation
         */
        THROTTLE_RANGE          = (1U << 0)
    };
};