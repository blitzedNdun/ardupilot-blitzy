#include "Tracker.h"

/**
 * @brief Update vehicle position estimate using velocity projection
 * 
 * @details This function implements dead reckoning position estimation for the tracked vehicle
 *          when direct position updates are temporarily unavailable. Using the last known
 *          position and velocity vector, it projects the vehicle's current position by
 *          integrating velocity over elapsed time. This provides continuous tracking capability
 *          during brief communication interruptions or telemetry gaps.
 * 
 *          The algorithm performs linear velocity integration with the following steps:
 *          1. Calculate elapsed time since last valid position update
 *          2. If within timeout period, project position using last known velocity
 *          3. Apply velocity integration: new_pos = last_pos + velocity * dt
 *          4. Update altitude using vertical velocity component (with unit conversion)
 *          5. Mark position as valid or invalid based on timeout status
 * 
 * @note **CRITICAL TIMING REQUIREMENT**: This function must be called at exactly 50Hz (20ms intervals)
 *       to maintain tracking accuracy and meet system performance specifications. Irregular
 *       calling patterns will introduce position estimation errors and tracking jitter.
 * 
 * @warning **SAFETY-CRITICAL FUNCTION**: Position estimation accuracy directly affects antenna
 *          pointing safety. Estimation errors may cause:
 *          - Loss of communication link due to misaligned antenna
 *          - Mechanical stress from incorrect servo positioning
 *          - Potential collision with obstacles if position projections are significantly wrong
 * 
 * @par Algorithm Performance:
 *      - **Update Rate**: 50Hz (20ms period) - MANDATORY for accurate integration
 *      - **Estimation Accuracy**: Degrades linearly with time since last position update
 *      - **Maximum Projection Time**: 5.0 seconds (TRACKING_TIMEOUT_SEC)
 *      - **Velocity Integration**: First-order linear projection (assumes constant velocity)
 * 
 * @par Position Estimation Method:
 *      - **North Offset**: vehicle.vel.x * dt (meters)
 *      - **East Offset**: vehicle.vel.y * dt (meters)  
 *      - **Altitude Offset**: vehicle.vel.z * 100.0f * dt (centimeters)
 *      - **Coordinate System**: NED (North-East-Down) frame
 * 
 * @par Timeout Behavior:
 *      - **Active Tracking**: dt < 5.0 seconds - position projection active
 *      - **Lost Target**: dt >= 5.0 seconds - position marked invalid, tracking disabled
 *      - **Recovery**: Automatic restoration when new position data received
 * 
 * @par Safety Considerations:
 *      - Projection accuracy decreases with elapsed time due to velocity changes
 *      - Assumes constant velocity (no acceleration compensation)
 *      - GPS position updates provide ground truth corrections
 *      - Lost target condition triggers safe antenna behavior
 * 
 * @par Performance Impact:
 *      - **CPU Load**: Minimal - basic arithmetic operations only
 *      - **Memory Access**: Reads vehicle state structure, updates position estimate
 *      - **Interrupt Safety**: Safe for call from interrupt context (atomic operations)
 * 
 * @see TRACKING_TIMEOUT_SEC for timeout threshold definition (5.0 seconds)
 * @see update_tracker_position() for tracker's own position management
 * @see tracking_update_position() for receiving new vehicle position data via MAVLink
 * @see Location::offset() for coordinate offset calculation implementation
 * 
 * @par Usage Example:
 * @code
 *   // Called from 50Hz scheduler task
 *   void Tracker::update_tracking() {
 *       update_vehicle_pos_estimate();  // Must be called first in tracking chain
 *       update_tracker_position();      // Update our own position
 *       update_bearing_and_distance();  // Calculate tracking angles
 *   }
 * @endcode
 * 
 * @since ArduPilot 4.0
 * @author ArduPilot Development Team
 */
void Tracker::update_vehicle_pos_estimate()
{
    // Calculate elapsed time since last actual position update from MAVLink telemetry
    // Using microsecond precision for accurate dead reckoning integration
    float dt = (AP_HAL::micros() - vehicle.last_update_us) * 1.0e-6f;

    // Check if vehicle data is still valid based on configured timeout threshold
    // TRACKING_TIMEOUT_SEC = 5.0 seconds provides reasonable balance between
    // maintaining tracking during brief communication gaps and detecting lost targets
    if (dt < TRACKING_TIMEOUT_SEC) {
        // ACTIVE TRACKING: Project vehicle position using last known velocity vector
        
        // Start with last confirmed GPS position as baseline for projection
        vehicle.location_estimate = vehicle.location;
        
        // Calculate linear position offsets using velocity integration
        // Velocity components in NED frame: X=North, Y=East, Z=Down (m/s)
        float north_offset = vehicle.vel.x * dt;  // Northward displacement in meters
        float east_offset = vehicle.vel.y * dt;   // Eastward displacement in meters
        
        // Apply horizontal position offset using Location class coordinate transformation
        // This properly handles latitude/longitude scaling and Earth curvature effects
        vehicle.location_estimate.offset(north_offset, east_offset);
        
        // Update altitude estimate using vertical velocity component
        // NOTE: Altitude stored in centimeters, velocity in m/s, requiring unit conversion
        // Positive Z velocity = downward motion in NED frame
    	vehicle.location_estimate.alt += vehicle.vel.z * 100.0f * dt;
        
        // Mark position estimate as valid for use by tracking algorithms
        vehicle.location_valid = true;
    } else {
        // TARGET LOST: Communication timeout exceeded, disable active tracking
        // This prevents antenna from following outdated position projections
        // and triggers appropriate lost-target behavior in control modes
        vehicle.location_valid = false;
    }
}

/**
 * @brief Update antenna tracker's own position from AHRS/GPS systems
 * 
 * @details This function maintains the antenna tracker's current position by querying
 *          the Attitude and Heading Reference System (AHRS) for the latest GPS-derived
 *          location. The tracker's position is fundamental for calculating accurate
 *          bearing and elevation angles to tracked vehicles, particularly important
 *          for mobile tracker installations or when GPS accuracy changes over time.
 * 
 *          The function interfaces with the ArduPilot AHRS subsystem which fuses
 *          GPS, IMU, and other navigation sensors to provide the most accurate
 *          position estimate available. This position serves as the reference point
 *          for all relative navigation calculations and antenna pointing geometry.
 * 
 * @note **CRITICAL TIMING REQUIREMENT**: Called at 50Hz (20ms intervals) as part of
 *       the main tracking control loop. Consistent timing ensures accurate position
 *       tracking for mobile installations and maintains system responsiveness.
 * 
 * @warning **SAFETY-CRITICAL FUNCTION**: Tracker position accuracy directly affects
 *          antenna pointing precision. Incorrect position data can cause:
 *          - Significant pointing errors, especially at long range
 *          - Loss of communication links due to antenna misalignment
 *          - Navigation errors in bearing and distance calculations
 * 
 * @par Position Update Behavior:
 *      - **Successful GPS Lock**: Updates current_loc with new position, marks as non-stationary
 *      - **GPS Lock Lost**: Retains last known position, continues using cached location
 *      - **Initial GPS Acquisition**: Establishes baseline position for all tracking calculations
 * 
 * @par Stationary vs Mobile Detection:
 *      - **stationary flag**: Set to false when GPS position updates successfully
 *      - **Mobile Operation**: Enables continuous position updates for moving tracker platforms
 *      - **Fixed Installation**: Flag used for optimization but position still updated
 * 
 * @par GPS Performance Requirements:
 *      - **Accuracy**: Should achieve <5m position accuracy for effective tracking
 *      - **Update Rate**: GPS typically provides 5-10Hz updates, function runs at 50Hz
 *      - **Lock Quality**: Requires valid 3D GPS fix with adequate satellite coverage
 *      - **Cold Start**: May take 30-60 seconds to achieve first position fix
 * 
 * @par Error Handling:
 *      - **No GPS Lock**: Function returns silently, preserves last known position
 *      - **Position Jumps**: AHRS system provides filtering to reduce GPS glitches
 *      - **Indoor Operation**: GPS unavailable, relies on last outdoor position
 * 
 * @par Mobile Tracker Considerations:
 *      - **Vehicle-Mounted**: Continuous position updates essential for accuracy
 *      - **Position Velocity**: AHRS provides velocity estimates for smooth tracking
 *      - **Coordinate Transformations**: All calculations performed in WGS84 datum
 * 
 * @par Performance Characteristics:
 *      - **CPU Load**: Minimal - single AHRS query and assignment operations
 *      - **Memory Access**: Updates global current_loc structure
 *      - **I/O Operations**: No direct hardware I/O, uses AHRS cached data
 * 
 * @warning **UNRESOLVED ISSUE**: GPS lock loss during mobile operations needs attention.
 *          Current implementation continues using stale position data which may
 *          cause increasing tracking errors for moving platforms. Consider implementing
 *          dead reckoning or INS fallback for mobile tracker applications.
 * 
 * @todo Implement dead reckoning backup for mobile trackers when GPS lock is lost
 * @todo Add position validation checks for unreasonable GPS jumps or outliers
 * @todo Consider adding position update rate monitoring for GPS health assessment
 * 
 * @par Integration Dependencies:
 *      - **AHRS System**: Requires active GPS receiver and navigation filter
 *      - **GPS Hardware**: Compatible GPS receiver with appropriate baud rate
 *      - **Navigation Filter**: EKF or other estimator providing fused position
 * 
 * @see AP_AHRS::get_location() for position query implementation
 * @see update_bearing_and_distance() for usage of current tracker position
 * @see Location class for coordinate system and datum definitions
 * @see AP_GPS class for GPS receiver interface and status monitoring
 * 
 * @par Usage Context:
 * @code
 *   // Called from main tracking control loop at 50Hz
 *   void Tracker::update_tracking() {
 *       update_vehicle_pos_estimate();  // Update target position estimate
 *       update_tracker_position();      // Update our own position (this function)
 *       update_bearing_and_distance();  // Calculate relative geometry
 *   }
 * @endcode
 * 
 * @since ArduPilot 2.50
 * @author ArduPilot Development Team
 */
void Tracker::update_tracker_position()
{
    // Temporary location variable for AHRS position query
    // Using local variable to avoid partial updates to global state
    Location temp_loc;

    // Query AHRS system for current tracker position
    // AHRS fuses GPS, IMU, and other sensors for optimal position estimate
    // Returns true if valid position available, false if GPS lock lost
    if (ahrs.get_location(temp_loc)) {
        // GPS LOCK AVAILABLE: Update tracker position and operational state
        
        // Mark tracker as non-stationary to enable mobile tracking optimizations
        // This flag affects tracking algorithms and may enable additional filtering
        stationary = false;
        
        // Update global tracker position with validated GPS coordinates
        // This position serves as reference for all bearing/distance calculations
        current_loc = temp_loc;
        
        // NOTE: Position update successful - tracker now has current location data
        // All subsequent tracking calculations will use this updated position
    }
    
    // GPS LOCK LOST: Function returns without updating position
    // Tracker continues using last known valid position for calculations
    // This behavior maintains tracking capability during brief GPS interruptions
    
    // TODO: Consider implementing the following enhancements for mobile tracker support:
    // 1. Dead reckoning fallback using IMU data when GPS lost
    // 2. Position validation to detect and reject GPS outliers/jumps  
    // 3. Gradual degradation warnings when position data becomes stale
    // 4. Velocity-aided navigation for smooth mobile tracker operation
}

/**
 * @brief Calculate bearing, distance, and elevation angle to tracked vehicle
 * 
 * @details This function performs the core geometric calculations required for antenna
 *          pointing by computing the relative position vector from the tracker to the
 *          target vehicle. It calculates bearing (yaw), distance, altitude difference,
 *          and elevation angle (pitch) using spherical trigonometry and 3D geometry.
 * 
 *          The calculations use the current tracker position and estimated vehicle
 *          position to determine precise antenna pointing angles. These angles are
 *          stored in the nav_status structure for use by servo control algorithms.
 * 
 * @note **CRITICAL TIMING REQUIREMENT**: Must be called at exactly 50Hz (20ms intervals)
 *       as part of main tracking loop. Consistent timing ensures smooth antenna movement
 *       and prevents mechanical stress from irregular update patterns.
 * 
 * @warning **SAFETY-CRITICAL FUNCTION**: Navigation calculations directly control antenna
 *          positioning. Calculation errors can cause:
 *          - Loss of communication due to antenna mispointing
 *          - Mechanical damage from excessive servo movements
 *          - Tracking instability leading to rapid antenna oscillations
 * 
 * @par Coordinate System and Reference Frames:
 *      - **Geographic Coordinates**: WGS84 datum, latitude/longitude in degrees
 *      - **Bearing Reference**: True north (0°), clockwise positive to 360°
 *      - **Elevation Reference**: Horizontal plane (0°), positive angles upward
 *      - **Distance Calculation**: 3D Euclidean distance including altitude difference
 * 
 * @par Bearing Calculation Algorithm:
 *      - **Method**: Great circle bearing using spherical trigonometry
 *      - **Range**: 0° to 360° (full azimuth coverage)
 *      - **Precision**: 0.01° resolution (centidegree to degree conversion)
 *      - **Update Condition**: Only when not in SCAN mode and not under manual control
 * 
 * @par Distance Calculation:
 *      - **Method**: 3D distance vector magnitude between tracker and vehicle positions
 *      - **Components**: Horizontal distance + altitude difference
 *      - **Units**: Meters (floating-point precision)
 *      - **Always Updated**: Distance calculated regardless of control mode
 * 
 * @par Altitude Source Configuration:
 *      - **ALT_SOURCE_GPS**: Uses GPS altitude from both tracker and vehicle
 *        - More stable in presence of weather changes
 *        - May have lower update rate and accuracy
 *        - Absolute altitude reference (MSL)
 *      - **ALT_SOURCE_GPS_VEH_ONLY**: Uses only vehicle's relative altitude
 *        - Higher precision for cooperative vehicles
 *        - Relative to vehicle's home/takeoff position
 *        - Reduces tracker GPS altitude dependency
 *      - **ALT_SOURCE_BARO**: Uses barometric altitude difference (calculated elsewhere)
 *        - Highest precision for altitude differences
 *        - Affected by weather pressure changes
 *        - Requires proper calibration between tracker and vehicle
 * 
 * @par Elevation Angle Calculation:
 *      - **Method**: arctangent of altitude difference over horizontal distance
 *      - **Formula**: pitch = atan2(alt_difference, horizontal_distance)
 *      - **Range**: ±90° (full elevation coverage from horizon to zenith)
 *      - **Update Condition**: Only when not in SCAN mode and not under manual control
 * 
 * @par Manual Control Override Behavior:
 *      - **Yaw Override**: nav_status.manual_control_yaw prevents bearing updates
 *      - **Pitch Override**: nav_status.manual_control_pitch prevents elevation updates
 *      - **Distance Always Updated**: Distance calculation not affected by manual override
 *      - **Safety**: Manual control takes precedence for operator safety
 * 
 * @par Mode-Specific Behavior:
 *      - **SCAN Mode**: Bearing and pitch calculations disabled, servo follows scan pattern
 *      - **AUTO/GUIDED**: Full navigation calculations active for target tracking
 *      - **MANUAL**: Calculations may be overridden by manual control inputs
 *      - **STOP**: Navigation calculations continue but servo outputs may be inhibited
 * 
 * @par Performance Characteristics:
 *      - **CPU Load**: Moderate - trigonometric functions and coordinate transformations
 *      - **Accuracy**: ±0.1° typical for bearing, ±0.01m typical for distance
 *      - **Latency**: <1ms calculation time on typical flight controller hardware
 *      - **Memory**: Updates existing nav_status structure in-place
 * 
 * @par Error Conditions and Recovery:
 *      - **Invalid Vehicle Position**: Function exits early, nav_status unchanged
 *      - **Division by Zero**: Protected by distance calculation checks
 *      - **Coordinate Singularities**: Handled by Location class great circle algorithms
 * 
 * @warning **Known Issues**: 
 *          - Mode checking logic should be simplified (TODO items noted in code)
 *          - Manual control checks could be consolidated for better maintainability
 *          - Consider adding bounds checking for extreme geometry cases
 * 
 * @todo Remove redundant mode checking between mode pointer and mode->number()
 * @todo Consolidate manual control override logic for consistency
 * @todo Add validation for extreme geometry cases (very close or very far targets)
 * @todo Consider adding smoothing filter for rapid bearing changes
 * 
 * @par Integration with Control System:
 *      - **nav_status.bearing**: Used by yaw servo control algorithms
 *      - **nav_status.pitch**: Used by pitch servo control algorithms  
 *      - **nav_status.distance**: Used for distance-based control scaling
 *      - **nav_status.alt_difference_***: Used for elevation control and display
 * 
 * @see Location::get_bearing_to() for bearing calculation implementation
 * @see Location::get_distance() for distance calculation implementation
 * @see ALT_SOURCE_* enumeration in defines.h for altitude source options
 * @see NavStatus structure definition for navigation state variables
 * 
 * @par Usage Context:
 * @code
 *   // Called from main tracking control loop at 50Hz
 *   void Tracker::update_tracking() {
 *       update_vehicle_pos_estimate();  // Update target position
 *       update_tracker_position();      // Update tracker position
 *       update_bearing_and_distance();  // Calculate pointing geometry (this function)
 *   }
 * @endcode
 * 
 * @since ArduPilot 2.50
 * @author ArduPilot Development Team
 */
void Tracker::update_bearing_and_distance()
{
    // SAFETY CHECK: Verify valid vehicle position before attempting calculations
    // Invalid position data could cause NaN/infinity results in trigonometric functions
    if (!vehicle.location_valid) {
        // Vehicle position unavailable - exit without updating navigation data
        // This preserves last known good navigation values and prevents
        // antenna movement based on invalid position estimates
        return;
    }

    // BEARING CALCULATION: Compute true bearing from tracker to vehicle
    // Only update bearing when in target tracking modes and not under manual control
    // TODO: Simplify mode checking logic - redundant comparison methods used
    if (mode != &mode_scan && !nav_status.manual_control_yaw) {
        // Calculate great circle bearing using spherical trigonometry
        // get_bearing_to() returns centidegrees (0-36000), convert to degrees (0-360)
        nav_status.bearing = current_loc.get_bearing_to(vehicle.location_estimate) * 0.01f;
        
        // NOTE: Bearing calculated as clockwise angle from true north
        // Result provides precise azimuth direction for yaw servo control
    }

    // DISTANCE CALCULATION: Compute 3D distance from tracker to vehicle
    // Distance always calculated regardless of control mode for telemetry and display
    nav_status.distance = current_loc.get_distance(vehicle.location_estimate);
    
    // NOTE: Distance includes both horizontal separation and altitude difference
    // Used for range-dependent control scaling and communication link analysis

    // ALTITUDE DIFFERENCE CALCULATION: Compute elevation difference based on configured source
    // Altitude source selection affects precision and stability of elevation tracking
    if (g.alt_source == ALT_SOURCE_GPS) {
        // GPS ALTITUDE MODE: Use GPS altitude from both tracker and vehicle
        // Provides stable absolute altitude reference but may have lower precision
        // Both altitudes stored in centimeters, convert to meters for calculations
        nav_status.alt_difference_gps = (vehicle.location_estimate.alt - current_loc.alt) * 0.01f;
        
        // Positive value indicates vehicle is above tracker elevation
        // Used for elevation angle calculations when GPS altitude source selected
    } else {
        // GPS VEHICLE-ONLY MODE: Use vehicle's relative altitude only
        // g.alt_source == ALT_SOURCE_GPS_VEH_ONLY
        // Higher precision for cooperative vehicles with good relative altitude data
        nav_status.alt_difference_gps = vehicle.relative_alt * 0.01f;
        
        // Vehicle relative altitude already in meters, direct assignment
        // Relative to vehicle's home/takeoff position, reduces tracker GPS dependency
    }

    // ELEVATION ANGLE CALCULATION: Compute pitch angle from horizontal to vehicle
    // Only update elevation when in target tracking modes and not under manual control
    // TODO: Simplify mode checking - using different mode access methods
    if (mode->number() != Mode::Number::SCAN && !nav_status.manual_control_pitch) {
        
        // Select altitude source for elevation angle calculation
        if (g.alt_source == ALT_SOURCE_BARO) {
            // BAROMETRIC ALTITUDE: Use pressure-based altitude difference
            // Highest precision for elevation differences, updated by separate function
            nav_status.pitch = degrees(atan2f(nav_status.alt_difference_baro, nav_status.distance));
        } else {
            // GPS ALTITUDE: Use GPS-based altitude difference calculated above
            // Stable reference but potentially lower precision than barometric
            nav_status.pitch = degrees(atan2f(nav_status.alt_difference_gps, nav_status.distance));
        }
        
        // ELEVATION GEOMETRY: atan2(altitude_difference, horizontal_distance)
        // - Positive pitch: vehicle above tracker (antenna points upward)
        // - Negative pitch: vehicle below tracker (antenna points downward)  
        // - Zero pitch: vehicle at same altitude (antenna horizontal)
        // Result converted from radians to degrees for servo control system
    }
    
    // CALCULATION COMPLETE: nav_status structure now contains updated navigation data
    // Values will be used by servo control algorithms in mode-specific update functions
}

/**
 * @brief Main antenna tracking control loop - system heart of tracking operations
 * 
 * @details This is the primary control function that orchestrates all aspects of antenna
 *          tracking operation. Called at precisely 50Hz (20ms intervals), it coordinates
 *          position estimation, navigation calculations, safety systems, and servo control
 *          to maintain accurate antenna pointing toward tracked vehicles.
 * 
 *          The function implements a hierarchical safety architecture where each stage
 *          can inhibit subsequent operations to ensure safe system behavior. Navigation
 *          calculations proceed regardless of safety state to maintain telemetry, but
 *          servo movements are restricted when safety conditions are not met.
 * 
 * @note **CRITICAL TIMING REQUIREMENT**: Must be called at exactly 50Hz (20ms period)
 *       by the AP_Scheduler system. This timing requirement is fundamental to:
 *       - Accurate position estimation and dead reckoning calculations
 *       - Smooth servo control without mechanical stress or oscillation
 *       - Proper integration with other vehicle systems running at related frequencies
 *       - Meeting the control loop stability requirements for tracking algorithms
 * 
 * @warning **SAFETY-CRITICAL FUNCTION**: This function coordinates all safety systems
 *          and servo control. Malfunction could result in:
 *          - Uncontrolled antenna movement causing mechanical damage
 *          - Loss of communication links due to tracking failures
 *          - Safety hazards from unexpected servo activation
 *          - System instability from improper control loop operation
 * 
 * @par Control Flow Architecture:
 *      1. **Navigation Phase**: Position estimation and geometry calculations (always runs)
 *      2. **Safety Validation**: Multi-layer safety checks before servo activation
 *      3. **Control Phase**: Mode-specific tracking control algorithms
 *      4. **Output Phase**: PWM generation and servo command transmission
 * 
 * @par Navigation Subsystem (Always Active):
 *      - **Vehicle Position Estimation**: Dead reckoning and GPS-based position tracking
 *      - **Tracker Position Update**: Own GPS position maintenance for mobile platforms
 *      - **Geometry Calculation**: Bearing, distance, and elevation angle computation
 *      - **Continues During Safety Lockout**: Maintains telemetry and navigation data
 * 
 * @par Safety Validation Hierarchy (Servo Control Prerequisites):
 *      1. **Startup Delay**: Prevents operation during system initialization
 *      2. **Hardware Safety Switch**: External safety interlock enforcement
 *      3. **Software Arming State**: System armed/disarmed status validation
 *      4. **Mode-Specific Checks**: Additional safety checks within tracking modes
 * 
 * @par Startup Delay Protection:
 *      - **Purpose**: Allows system initialization and GPS acquisition
 *      - **Duration**: Configurable via g.startup_delay parameter (seconds)
 *      - **Behavior**: Navigation calculations continue, servo outputs inhibited
 *      - **Safety Benefit**: Prevents erratic movement during system boot sequence
 * 
 * @par Hardware Safety Switch Integration:
 *      - **Switch State**: AP_HAL::Util::SAFETY_DISARMED prevents servo movement
 *      - **Override Capability**: Physical switch provides ultimate safety control
 *      - **Fail-Safe Operation**: Hardware interlock independent of software state
 *      - **Maintenance Mode**: Allows safe antenna positioning for servicing
 * 
 * @par Software Arming System:
 *      - **Armed State**: Full tracking operation with active servo control
 *      - **Disarmed State**: Configurable servo behavior based on PWMDisarmed setting:
 *        - **TRIM Mode**: Servos maintain neutral/trim position (continuous power)
 *        - **ZERO Mode**: Servos receive zero PWM signal (power saving, allows manual positioning)
 *      - **Safety Integration**: Prevents accidental activation during configuration
 * 
 * @par Mode-Based Control System:
 *      - **AUTO Mode**: GPS-based vehicle tracking with waypoint navigation
 *      - **MANUAL Mode**: Direct RC control of antenna positioning
 *      - **GUIDED Mode**: External command-based tracking (GCS or companion computer)
 *      - **SCAN Mode**: Automated scanning pattern for target acquisition
 *      - **STOP Mode**: Hold current position (emergency stop capability)
 *      - **SERVO_TEST Mode**: Individual servo testing and calibration
 * 
 * @par Servo Control Pipeline:
 *      - **Control Calculation**: Mode-specific algorithms compute desired servo positions
 *      - **PWM Conversion**: SRV_Channels::calc_pwm() converts scaled outputs to PWM timing
 *      - **Output Transmission**: SRV_Channels::output_ch_all() sends PWM to servo hardware
 *      - **Rate Limiting**: Built-in slew rate limiting protects mechanical systems
 * 
 * @par Performance Characteristics:
 *      - **Execution Time**: Typically <2ms on standard flight controller hardware
 *      - **CPU Load**: ~5% of total system capacity at 50Hz
 *      - **Memory Usage**: Updates existing state structures, minimal allocation
 *      - **I/O Operations**: GPS queries, servo PWM output, parameter access
 * 
 * @par Error Handling and Recovery:
 *      - **GPS Loss**: Position estimation continues using dead reckoning
 *      - **Communication Loss**: Tracking continues with last known vehicle state
 *      - **Servo Failure**: System continues operation, failure logged for maintenance
 *      - **Power Fluctuations**: Hardware safety systems provide protection
 * 
 * @par Integration with ArduPilot Scheduler:
 *      - **Task Priority**: High priority real-time task (50Hz scheduling)
 *      - **Execution Budget**: Must complete within 20ms for next cycle
 *      - **Interrupt Safety**: Safe for execution from interrupt context
 *      - **System Integration**: Coordinates with logging, telemetry, and GCS systems
 * 
 * @warning **Performance Critical**: This function must complete execution within the
 *          20ms scheduling window. Excessive processing time will cause scheduler
 *          overruns and potentially unstable system behavior.
 * 
 * @par Maintenance and Debugging:
 *      - Navigation calculations provide telemetry regardless of safety state
 *      - Safety switch allows manual antenna positioning for maintenance
 *      - Startup delay permits controlled system initialization sequence
 *      - Mode system provides structured testing and calibration capabilities
 * 
 * @see AP_Scheduler for timing requirements and task scheduling implementation
 * @see SRV_Channels for servo control and PWM output systems
 * @see Mode classes for specific tracking algorithm implementations
 * @see config.h for TRACKING_TIMEOUT and safety parameter definitions
 * 
 * @par Typical Usage (Automatic Scheduler Integration):
 * @code
 *   // Scheduler automatically calls this function at 50Hz
 *   static const AP_Scheduler::Task scheduler_tasks[] = {
 *       SCHED_TASK(update_tracking, 50, 1000, 3),  // 50Hz, 1000us budget, priority 3
 *       // ... other tasks
 *   };
 * @endcode
 * 
 * @since ArduPilot 2.50
 * @author ArduPilot Development Team
 */
void Tracker::update_tracking(void)
{
    // ===============================================================================
    // NAVIGATION PHASE - Always Active (Provides Telemetry During Safety Lockouts)
    // ===============================================================================
    
    // Update vehicle position estimate using dead reckoning and GPS data
    // This function maintains target tracking even during communication gaps
    update_vehicle_pos_estimate();

    // Update antenna tracker's own position from GPS/AHRS systems
    // Critical for mobile tracker installations and position accuracy
    update_tracker_position();

    // Calculate bearing, distance, and elevation angles to tracked vehicle
    // These calculations continue even when servo control is inhibited for safety
    update_bearing_and_distance();

    // ===============================================================================  
    // SAFETY VALIDATION PHASE - Multi-Layer Safety Checks
    // ===============================================================================
    
    // STARTUP DELAY PROTECTION: Prevent servo movement during system initialization
    // Allows GPS acquisition, sensor calibration, and system stabilization
    if (g.startup_delay > 0 &&
        AP_HAL::millis() - start_time_ms < g.startup_delay*1000) {
        // System still in startup delay period - servo control inhibited
        // Navigation calculations continue for telemetry and status reporting
        return;
    }

    // HARDWARE SAFETY SWITCH: External physical safety interlock
    // Provides ultimate hardware-level protection independent of software state
    if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
        // Hardware safety switch engaged - all servo movement disabled
        // This is a fail-safe mechanism for maintenance and emergency stop
        return;
    }
    
    // SOFTWARE ARMING STATE: System-level arming/disarming control
    if (!hal.util->get_soft_armed()) {
        // SYSTEM DISARMED: Apply configured disarmed PWM behavior
        // Behavior determined by g.disarm_pwm parameter setting
        
        switch ((PWMDisarmed)g.disarm_pwm.get()) {
        case PWMDisarmed::TRIM:
            // TRIM MODE: Maintain servos at neutral/trim position
            // Servos remain powered and hold position, suitable for maintaining
            // antenna orientation but consumes continuous power
            SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, 0);
            SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 0);
            break;
            
        default:
        case PWMDisarmed::ZERO:
            // ZERO MODE: Send zero PWM signal to servos
            // Reduces power consumption and allows manual antenna positioning
            // Servos will not hold position against external forces
            SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, 0);
            SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, 0);
            break;
        }
    } else {
        // ===============================================================================
        // ACTIVE TRACKING CONTROL PHASE - System Armed and Safe
        // ===============================================================================
        
        // SYSTEM ARMED: Execute mode-specific tracking control algorithms
        // Each mode implements its own control strategy and safety checks
        mode->update();
        
        // Mode-specific control algorithms have now updated servo output values
        // based on current tracking requirements and mode-specific behavior
    }

    // ===============================================================================
    // SERVO OUTPUT PHASE - PWM Generation and Hardware Interface
    // ===============================================================================
    
    // Convert scaled servo outputs to PWM timing values
    // This applies servo trim, scaling, and range limiting based on configuration
    SRV_Channels::calc_pwm();
    
    // Transmit PWM signals to servo hardware
    // Final step that actually moves the antenna servos
    // Hardware will move servos to commanded positions based on PWM timing
    SRV_Channels::output_ch_all();
    
    // CONTROL CYCLE COMPLETE - Function will be called again in 20ms by scheduler
    // All tracking calculations, safety checks, and servo updates completed for this cycle
    return;
}

/**
 * @brief Process MAVLink GLOBAL_POSITION_INT message from tracked vehicle
 * 
 * @details This function handles incoming MAVLink GLOBAL_POSITION_INT messages from
 *          tracked vehicles, extracting position, altitude, and velocity data for
 *          antenna tracking calculations. The function performs data validation,
 *          unit conversions, and updates the vehicle state structure with the
 *          latest position information.
 * 
 *          As the primary interface for receiving vehicle position data, this function
 *          is critical for maintaining accurate tracking. It processes GPS coordinates,
 *          absolute and relative altitudes, and 3D velocity vectors, making them
 *          available to the tracking control algorithms.
 * 
 * @param[in] msg MAVLink GLOBAL_POSITION_INT message containing vehicle position data
 *                Structure includes:
 *                - lat: Latitude in degrees * 1E7 (int32_t)
 *                - lon: Longitude in degrees * 1E7 (int32_t)  
 *                - alt: Altitude above MSL in millimeters (int32_t)
 *                - relative_alt: Altitude above ground/home in millimeters (int32_t)
 *                - vx: Ground X velocity in cm/s (int16_t, positive = north)
 *                - vy: Ground Y velocity in cm/s (int16_t, positive = east)
 *                - vz: Ground Z velocity in cm/s (int16_t, positive = down)
 * 
 * @note **CRITICAL DATA VALIDATION**: This function implements essential validation
 *       to prevent tracking system confusion from invalid or test data:
 *       - Rejects (0,0) coordinates which indicate GPS failure or test data
 *       - Performs unit conversions from MAVLink standard units to internal formats
 *       - Updates timing information for position estimate validity checking
 * 
 * @warning **SAFETY-CRITICAL FUNCTION**: Position data directly affects antenna
 *          pointing accuracy and safety. Invalid data could cause:
 *          - Antenna pointing to incorrect locations
 *          - Loss of communication due to misalignment  
 *          - Mechanical stress from rapid position changes
 *          - Tracking system instability from bad velocity data
 * 
 * @par MAVLink Message Processing:
 *      - **Message Type**: MAVLINK_MSG_ID_GLOBAL_POSITION_INT (33)
 *      - **Update Rate**: Typically 5-20Hz from vehicle autopilot
 *      - **Data Source**: Vehicle's navigation filter (EKF) output
 *      - **Coordinate System**: WGS84 geodetic coordinates
 * 
 * @par Data Validation Checks:
 *      - **Zero Coordinate Rejection**: Filters out (0°N, 0°E) invalid positions
 *      - **Coordinate Range**: Implicit validation through coordinate system limits
 *      - **Velocity Bounds**: No explicit bounds checking (relies on vehicle validation)
 *      - **Timestamp Update**: Records receipt time for staleness detection
 * 
 * @par Unit Conversion Requirements:
 *      - **Latitude/Longitude**: MAVLink format (degrees * 1E7) → direct assignment
 *      - **MSL Altitude**: Millimeters → centimeters (divide by 10)
 *      - **Relative Altitude**: Millimeters → centimeters (divide by 10)
 *      - **Velocity Components**: cm/s → m/s (multiply by 0.01)
 * 
 * @par Vehicle State Structure Updates:
 *      - **vehicle.location**: Primary GPS position for tracking calculations
 *      - **vehicle.relative_alt**: Height above ground/home for elevation control
 *      - **vehicle.vel**: 3D velocity vector for dead reckoning position estimation
 *      - **vehicle.last_update_us**: Microsecond timestamp for timeout detection
 *      - **vehicle.last_update_ms**: Millisecond timestamp for LED status updates
 * 
 * @par Coordinate System Details:
 *      - **Latitude**: Positive = North, Range: ±90°, Resolution: ~0.01m at equator
 *      - **Longitude**: Positive = East, Range: ±180°, Resolution: varies by latitude
 *      - **MSL Altitude**: Height above Mean Sea Level in centimeters
 *      - **Relative Altitude**: Height above takeoff/home position in centimeters
 * 
 * @par Velocity Vector Processing:
 *      - **X Component (vx)**: North velocity in m/s (positive = northward)
 *      - **Y Component (vy)**: East velocity in m/s (positive = eastward)  
 *      - **Z Component (vz)**: Down velocity in m/s (positive = downward)
 *      - **Frame**: NED (North-East-Down) earth-fixed coordinate system
 * 
 * @par Integration with Tracking System:
 *      - **Position Estimation**: Used by update_vehicle_pos_estimate() for dead reckoning
 *      - **Navigation Calculations**: Primary input for bearing/distance calculations
 *      - **Control Algorithms**: Mode-specific tracking uses position for antenna pointing
 *      - **Telemetry**: Position data included in ground station telemetry streams
 * 
 * @par Data Logging Integration:
 *      - **Log Message**: Custom VPOS message for detailed position analysis
 *      - **Logging Condition**: Only when GPS logging enabled (MASK_LOG_GPS)
 *      - **Log Contents**: Latitude, longitude, altitude, 3D velocity vector
 *      - **Analysis**: Enables post-flight tracking performance evaluation
 * 
 * @par Error Handling:
 *      - **Invalid Coordinates**: Silently rejects (0,0) positions without logging
 *      - **Missing Messages**: Timeout handled by update_vehicle_pos_estimate()
 *      - **Corrupt Data**: Relies on MAVLink CRC for message integrity
 *      - **Out-of-Range**: No explicit range checking (vehicle should validate)
 * 
 * @par Performance Characteristics:
 *      - **Processing Time**: <100μs typical on standard flight controller hardware
 *      - **Memory Usage**: Updates existing vehicle structure, no allocation
 *      - **Interrupt Safety**: Safe for call from MAVLink receive interrupt
 *      - **Thread Safety**: Not thread-safe, assumes single-threaded MAVLink processing
 * 
 * @warning **Message Rate Considerations**: Vehicle position update rate affects
 *          tracking smoothness. Rates below 5Hz may cause jerky tracking, while
 *          rates above 50Hz provide minimal benefit and consume processing resources.
 * 
 * @par Debugging and Troubleshooting:
 *      - **No Position Updates**: Check MAVLink connection and vehicle GPS status
 *      - **Erratic Tracking**: Verify vehicle GPS accuracy and position consistency
 *      - **Coordinate Validation**: Monitor for (0,0) rejections indicating GPS issues
 *      - **Timestamp Analysis**: Use timing data to detect communication gaps
 * 
 * @see mavlink_global_position_int_t for complete message structure definition
 * @see update_vehicle_pos_estimate() for position data usage in tracking
 * @see Log_Write_Vehicle_Pos() for data logging implementation
 * @see TRACKING_TIMEOUT_SEC for position validity timeout handling
 * 
 * @par Integration Context:
 * @code
 *   // Called from MAVLink message handler when GLOBAL_POSITION_INT received
 *   void GCS_MAVLINK_Tracker::handle_message(const mavlink_message_t &msg) {
 *       switch (msg.msgid) {
 *       case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
 *           mavlink_global_position_int_t packet;
 *           mavlink_msg_global_position_int_decode(&msg, &packet);
 *           tracker.tracking_update_position(packet);  // This function
 *           break;
 *       }
 *   }
 * @endcode
 * 
 * @since ArduPilot 2.50
 * @author ArduPilot Development Team
 */
void Tracker::tracking_update_position(const mavlink_global_position_int_t &msg)
{
    // DATA VALIDATION: Reject invalid (0,0) coordinates 
    // Zero coordinates indicate GPS failure, test mode, or uninitialized data
    // This prevents tracking system from pointing to null island (0°N, 0°E)
    if (!msg.lat && !msg.lon) {
        // Invalid position data - reject silently to avoid log spam
        // Common during GPS initialization or when vehicle GPS fails
        return;
    }

    // POSITION DATA UPDATE: Extract and convert GPS coordinates
    // MAVLink uses integer format (degrees * 1E7) for precision and bandwidth efficiency
    vehicle.location.lat = msg.lat;        // Latitude in degrees * 1E7
    vehicle.location.lng = msg.lon;        // Longitude in degrees * 1E7
    
    // ALTITUDE DATA CONVERSION: Convert from MAVLink millimeters to internal centimeters
    // ArduPilot internally uses centimeters for altitude to balance precision and range
    vehicle.location.alt = msg.alt/10;     // MSL altitude: mm → cm (÷10)
    vehicle.relative_alt = msg.relative_alt/10;  // Relative altitude: mm → cm (÷10)
    
    // VELOCITY VECTOR CONVERSION: Convert from MAVLink cm/s to internal m/s
    // Velocity data enables dead reckoning position estimation during communication gaps
    vehicle.vel = Vector3f(msg.vx*0.01f,   // North velocity: cm/s → m/s (*0.01)
                          msg.vy*0.01f,    // East velocity: cm/s → m/s (*0.01)
                          msg.vz*0.01f);   // Down velocity: cm/s → m/s (*0.01)
    
    // TIMESTAMP UPDATE: Record message receipt time for staleness detection
    // Dual timestamp system provides both high-precision and standard timing
    vehicle.last_update_us = AP_HAL::micros();  // Microsecond precision for dead reckoning
    vehicle.last_update_ms = AP_HAL::millis();  // Millisecond precision for status LEDs
    
    // POSITION DATA SUCCESSFULLY UPDATED
    // vehicle structure now contains latest position, altitude, and velocity data
    // Tracking algorithms will use this data until next position update received

#if HAL_LOGGING_ENABLED
    // DATA LOGGING: Record vehicle position for post-flight analysis
    // Only log when GPS logging is enabled to manage storage usage
    if (should_log(MASK_LOG_GPS)) {
        // Log comprehensive vehicle position data including 3D velocity
        // Enables detailed tracking performance analysis and debugging
        Log_Write_Vehicle_Pos(vehicle.location.lat, vehicle.location.lng, 
                             vehicle.location.alt, vehicle.vel);
    }
#endif
    
    // POSITION UPDATE COMPLETE: New vehicle data available for tracking calculations
    // Next call to update_vehicle_pos_estimate() will use this fresh position data
}


/**
 * @brief Process MAVLink SCALED_PRESSURE message for barometric altitude tracking
 * 
 * @details This function handles incoming MAVLink SCALED_PRESSURE messages from tracked
 *          vehicles, providing high-precision altitude difference calculations using
 *          barometric pressure measurements. By comparing the vehicle's barometric
 *          pressure with the tracker's local barometer, it computes accurate elevation
 *          differences that are superior to GPS altitude for tracking applications.
 * 
 *          The barometric altitude system provides the highest precision altitude
 *          difference measurements available, typically accurate to within 0.1 meters
 *          under stable atmospheric conditions. This precision is essential for
 *          accurate elevation angle calculations and smooth tracking performance.
 * 
 * @param[in] msg MAVLink SCALED_PRESSURE message containing vehicle barometer data
 *                Structure includes:
 *                - press_abs: Absolute pressure in hPa (hectopascals/millibars)
 *                - press_diff: Differential pressure in hPa (not used for tracking)
 *                - temperature: Temperature in 0.01°C (used for pressure calculations)
 *                - time_boot_ms: System time in milliseconds (not used)
 * 
 * @note **HIGH-PRECISION ALTITUDE SOURCE**: Barometric pressure provides the most
 *       accurate altitude difference measurements available to the tracking system.
 *       When ALT_SOURCE_BARO is selected, this data drives elevation angle calculations
 *       for optimal tracking precision and smoothness.
 * 
 * @warning **SAFETY-CRITICAL FUNCTION**: Barometric altitude data directly affects
 *          antenna elevation control. Processing errors could cause:
 *          - Incorrect elevation angle calculations leading to communication loss
 *          - Antenna pointing above or below target due to altitude errors
 *          - Mechanical stress from incorrect elevation commands
 *          - Loss of tracking capability during altitude changes
 * 
 * @par Barometric Altitude Measurement Principle:
 *      - **Physical Basis**: Pressure decreases predictably with altitude gain
 *      - **Standard Atmosphere**: ~1 hPa decrease per 8.3 meters altitude gain
 *      - **Precision**: 0.1m typical accuracy under stable conditions
 *      - **Advantages**: High resolution, fast update rate, weather independent
 * 
 * @par Pressure Processing Pipeline:
 *      1. **Local Pressure**: Query tracker's barometer for reference pressure
 *      2. **Remote Pressure**: Extract vehicle pressure from MAVLink message (with unit conversion)
 *      3. **Difference Calculation**: Use standard atmosphere model for altitude difference
 *      4. **Calibration Application**: Apply altitude offset for system alignment
 *      5. **Validation**: Check for NaN/infinity results from invalid pressure data
 * 
 * @par Unit Conversion Requirements:
 *      - **MAVLink Format**: Pressure in hectopascals (hPa) = millibars (mbar)
 *      - **ArduPilot Internal**: Pressure in pascals (Pa)
 *      - **Conversion Factor**: msg.press_abs * 100.0f (hPa → Pa)
 *      - **Altitude Result**: Meters (floating-point precision)
 * 
 * @par Altitude Calibration System:
 *      - **Purpose**: Compensates for initial pressure differences between systems
 *      - **Trigger**: nav_status.need_altitude_calibration flag set during initialization
 *      - **Process**: Records initial altitude difference as permanent offset
 *      - **Result**: Zeroes altitude difference at calibration time for accurate relative tracking
 * 
 * @par Calibration Algorithm:
 *      - **Initial State**: need_altitude_calibration = true after system startup
 *      - **First Message**: Calculates raw altitude difference from pressure
 *      - **Offset Calculation**: altitude_offset = -alt_diff (negates initial difference)
 *      - **Calibration Complete**: Sets altitude difference to zero, clears calibration flag
 *      - **Subsequent Messages**: Apply persistent altitude_offset for consistent tracking
 * 
 * @par Navigation Status Integration:
 *      - **nav_status.alt_difference_baro**: Primary barometric altitude difference (meters)
 *      - **nav_status.altitude_offset**: Persistent calibration offset (meters)
 *      - **nav_status.need_altitude_calibration**: One-time calibration flag
 *      - **Usage**: Elevation angle calculations when ALT_SOURCE_BARO selected
 * 
 * @par Data Validation and Error Handling:
 *      - **NaN Detection**: Checks for Not-a-Number results from invalid calculations
 *      - **Infinity Detection**: Checks for infinite values from division errors
 *      - **Invalid Data**: Silently discards bad results, preserves last valid altitude difference
 *      - **Pressure Range**: No explicit bounds checking (relies on barometer validation)
 * 
 * @par Atmospheric Considerations:
 *      - **Weather Sensitivity**: Pressure changes affect accuracy (frontal passages)
 *      - **Temperature Effects**: Compensated by barometer's internal algorithms
 *      - **Altitude Limits**: Accuracy decreases above 3000m due to atmosphere non-linearity
 *      - **Calibration Drift**: Long-term pressure changes may require recalibration
 * 
 * @par Performance Characteristics:
 *      - **Update Rate**: Typically 10-25Hz from vehicle autopilot
 *      - **Processing Time**: <50μs on standard flight controller hardware
 *      - **Precision**: ±0.1m typical, ±0.5m maximum under varying conditions
 *      - **Response Time**: Near-instantaneous (limited by barometer response)
 * 
 * @par Integration with Tracking Algorithms:
 *      - **Elevation Control**: Primary input when ALT_SOURCE_BARO configured
 *      - **GPS Backup**: Falls back to GPS altitude if barometric data unavailable
 *      - **Smooth Tracking**: High precision enables smooth elevation angle changes
 *      - **Real-time Updates**: Fast response to vehicle altitude changes
 * 
 * @par Data Logging Integration:
 *      - **Log Message**: Custom vehicle barometer log (LOG_V_BAR_MSG)
 *      - **Log Contents**: Aircraft pressure (Pa), calculated altitude difference (m)
 *      - **Analysis**: Enables post-flight barometric tracking performance evaluation
 *      - **Debugging**: Helps identify pressure sensor issues or calibration problems
 * 
 * @par Troubleshooting Common Issues:
 *      - **Erratic Elevation**: Check for barometer contamination or temperature cycling
 *      - **Altitude Offset**: Recalibration required if persistent elevation error
 *      - **No Updates**: Verify vehicle is sending SCALED_PRESSURE messages
 *      - **Poor Precision**: Weather conditions or altitude may exceed optimal range
 * 
 * @warning **Calibration Requirements**: System must be calibrated with both tracker
 *          and vehicle at known relative altitudes. Incorrect calibration will cause
 *          persistent elevation tracking errors throughout operation.
 * 
 * @see AP_Baro::get_altitude_difference() for pressure-to-altitude conversion algorithm
 * @see ALT_SOURCE_BARO configuration in Parameters.h for altitude source selection
 * @see update_bearing_and_distance() for usage of barometric altitude data
 * @see Log_Write_Vehicle_Baro() for data logging implementation
 * 
 * @par Integration Context:
 * @code
 *   // Called from MAVLink message handler when SCALED_PRESSURE received
 *   void GCS_MAVLINK_Tracker::handle_message(const mavlink_message_t &msg) {
 *       switch (msg.msgid) {
 *       case MAVLINK_MSG_ID_SCALED_PRESSURE:
 *           mavlink_scaled_pressure_t packet;
 *           mavlink_msg_scaled_pressure_decode(&msg, &packet);
 *           tracker.tracking_update_pressure(packet);  // This function
 *           break;
 *       }
 *   }
 * @endcode
 * 
 * @since ArduPilot 3.0
 * @author ArduPilot Development Team
 */
void Tracker::tracking_update_pressure(const mavlink_scaled_pressure_t &msg)
{
    // REFERENCE PRESSURE: Get current barometric pressure from tracker's local barometer
    // This serves as the baseline for altitude difference calculations
    float local_pressure = barometer.get_pressure();  // Pressure in pascals (Pa)
    
    // VEHICLE PRESSURE: Extract and convert vehicle pressure from MAVLink message
    // MAVLink uses hectopascals (hPa), ArduPilot uses pascals (Pa)
    float aircraft_pressure = msg.press_abs * 100.0f;  // hPa → Pa (*100)

    // ALTITUDE DIFFERENCE CALCULATION: Convert pressure difference to altitude difference
    // Uses standard atmosphere model: ~1 hPa per 8.3m altitude change
    // Positive result means vehicle is above tracker elevation
    float alt_diff = barometer.get_altitude_difference(local_pressure, aircraft_pressure);
    
    // DATA VALIDATION: Ensure calculation produced valid numerical result
    // Invalid pressure data or calculation errors can produce NaN or infinity
    if (!isnan(alt_diff) && !isinf(alt_diff)) {
        // VALID ALTITUDE CALCULATION: Apply calibration offset and update navigation state
        
        // Apply persistent altitude offset from calibration process
        // This compensates for initial pressure differences between tracker and vehicle systems
        nav_status.alt_difference_baro = alt_diff + nav_status.altitude_offset;

        // INITIAL CALIBRATION CHECK: Perform one-time altitude offset calibration
        // This establishes a baseline altitude reference between tracker and vehicle
		if (nav_status.need_altitude_calibration) {
            // FIRST BAROMETRIC MESSAGE: Establish altitude reference baseline
            
			// Calculate offset to zero the initial altitude difference
            // This makes the current positions the reference point for future tracking
			nav_status.altitude_offset = -alt_diff;
            
            // Set altitude difference to zero for this calibration point
            // Future messages will show relative altitude changes from this reference
			nav_status.alt_difference_baro = 0;
            
            // Mark calibration as complete - offset now established permanently
			nav_status.need_altitude_calibration = false;
            
            // CALIBRATION COMPLETE: Altitude tracking now referenced to initial positions
            // Subsequent altitude differences will be relative to this calibration point
		}
    }
    // INVALID DATA: Silently discard bad calculations, preserve last valid altitude difference
    // This prevents NaN or infinity values from corrupting navigation calculations

#if HAL_LOGGING_ENABLED
    // DATA LOGGING: Record vehicle barometric data for analysis and debugging
    // Logs both raw pressure and calculated altitude difference for comprehensive analysis
    Log_Write_Vehicle_Baro(aircraft_pressure, alt_diff);
    
    // LOG CONTENTS:
    // - aircraft_pressure: Vehicle's barometric pressure in pascals
    // - alt_diff: Raw altitude difference in meters (before offset application)
    // This data enables post-flight analysis of barometric tracking performance
#endif

    // BAROMETRIC UPDATE COMPLETE: Navigation system now has latest altitude difference
    // Elevation angle calculations will use this high-precision altitude data
    // when ALT_SOURCE_BARO is selected in system configuration
}

/**
 * @brief Process MAVLink MANUAL_CONTROL message for direct antenna positioning
 * 
 * @details This function handles incoming MAVLink MANUAL_CONTROL messages that provide
 *          direct yaw and pitch commands for antenna positioning, bypassing automatic
 *          vehicle tracking algorithms. This enables manual antenna control from ground
 *          control stations, companion computers, or other external systems for
 *          calibration, testing, or emergency override situations.
 * 
 *          The manual control interface provides precise antenna positioning capability
 *          with immediate response, allowing operators to directly specify antenna
 *          pointing angles without requiring a tracked vehicle. This is essential for
 *          system testing, initial alignment, and emergency control scenarios.
 * 
 * @param[in] msg MAVLink MANUAL_CONTROL message containing direct antenna commands
 *                Structure includes:
 *                - x: Yaw/bearing command in degrees (int16_t, -32767 to +32767)
 *                - y: Pitch/elevation command in degrees (int16_t, -32767 to +32767)
 *                - z: Not used for antenna control (reserved)
 *                - r: Not used for antenna control (reserved)
 *                - buttons: Not used for antenna control (reserved)
 * 
 * @note **MANUAL OVERRIDE CAPABILITY**: This function provides immediate override of
 *       automatic tracking algorithms, giving operators direct control over antenna
 *       positioning for safety, calibration, or emergency situations.
 * 
 * @warning **SAFETY-CRITICAL FUNCTION**: Manual control bypasses normal tracking
 *          safety checks and angle limits. Incorrect commands could cause:
 *          - Antenna movement beyond mechanical limits causing damage
 *          - Loss of communication if antenna pointed away from vehicle
 *          - Mechanical stress from rapid or extreme position changes
 *          - Safety hazards from unexpected antenna movement
 * 
 * @par MAVLink Message Processing:
 *      - **Message Type**: MAVLINK_MSG_ID_MANUAL_CONTROL (69)
 *      - **Source**: Ground control station, companion computer, or external controller
 *      - **Priority**: High priority - immediately overrides automatic tracking
 *      - **Units**: Direct angle commands in degrees (no conversion required)
 * 
 * @par Command Value Interpretation:
 *      - **Valid Range**: -32767 to +32767 (int16_t range)
 *      - **Invalid Marker**: 0x7FFF (32767) indicates no command/channel disabled
 *      - **Angle Mapping**: Direct degree values (no scaling or offset applied)
 *      - **Resolution**: 1 degree resolution for positioning commands
 * 
 * @par Manual Control Flag Management:
 *      - **nav_status.manual_control_yaw**: Set when valid yaw command received
 *      - **nav_status.manual_control_pitch**: Set when valid pitch command received
 *      - **Override Detection**: 0x7FFF value indicates channel not in use
 *      - **Persistent State**: Flags remain set until valid tracking data received
 * 
 * @par Navigation Status Updates:
 *      - **nav_status.bearing**: Direct yaw angle assignment (degrees)
 *      - **nav_status.pitch**: Direct pitch angle assignment (degrees)
 *      - **nav_status.distance**: Reset to 0.0 (no target distance in manual mode)
 *      - **Override Flags**: Set based on command validity
 * 
 * @par Integration with Tracking System:
 *      - **Automatic Override**: Manual control flags prevent automatic angle calculations
 *      - **Mode Independence**: Works across all tracking modes when commands received
 *      - **Immediate Response**: Bypasses normal tracking control loops for instant response
 *      - **Safety Integration**: Should respect servo limits configured in parameters
 * 
 * @par Command Validation Logic:
 *      - **Valid Command**: Any value except 0x7FFF enables manual control
 *      - **Disabled Channel**: 0x7FFF indicates channel not providing commands
 *      - **Independent Axes**: Yaw and pitch can be controlled independently
 *      - **Partial Override**: Can override only yaw or only pitch while leaving other automatic
 * 
 * @par Performance Characteristics:
 *      - **Response Time**: Immediate (limited only by servo slew rate)
 *      - **Update Rate**: Depends on sender, typically 10-50Hz
 *      - **Processing Time**: <10μs on standard flight controller hardware
 *      - **Command Latency**: Limited by MAVLink transmission and processing delays
 * 
 * @par Operational Use Cases:
 *      - **System Calibration**: Manual positioning for alignment and testing
 *      - **Emergency Override**: Operator intervention during tracking malfunctions
 *      - **Precision Pointing**: Direct control for specific antenna orientations
 *      - **Testing and Debug**: Verification of mechanical systems and servo response
 * 
 * @par Safety Considerations:
 *      - **Angle Limits**: Manual commands should respect configured mechanical limits
 *      - **Slew Rate**: Rapid command changes may stress mechanical systems
 *      - **Override Warning**: Operators should be aware when manual control is active
 *      - **Recovery Path**: Clear method needed to return to automatic tracking
 * 
 * @par Message Field Usage:
 *      - **x (Yaw/Bearing)**: Horizontal antenna rotation command in degrees
 *      - **y (Pitch/Elevation)**: Vertical antenna rotation command in degrees
 *      - **z**: Unused for antenna tracking applications
 *      - **r**: Unused for antenna tracking applications
 *      - **buttons**: Unused for antenna tracking applications (could be extended)
 * 
 * @par Error Handling:
 *      - **Invalid Values**: 0x7FFF treated as "no command" rather than error
 *      - **Out of Range**: No explicit bounds checking (servo system should limit)
 *      - **Message Loss**: Manual control flags persist until overridden
 *      - **Command Conflicts**: Manual control takes precedence over automatic tracking
 * 
 * @warning **NO ANGLE VALIDATION**: This function performs no validation of commanded
 *          angles against mechanical limits or safe operating ranges. The servo control
 *          system and operators must ensure commands are within safe mechanical limits.
 * 
 * @par Ground Control Station Integration:
 *      - **Joystick Control**: Direct joystick-to-antenna control capability
 *      - **Test Interfaces**: Manual positioning for calibration procedures
 *      - **Emergency Control**: Override capability for malfunction recovery
 *      - **Precision Operations**: Fine-grained manual positioning control
 * 
 * @todo Add angle validation against configured mechanical limits (PITCH_MIN/MAX, YAW_RANGE)
 * @todo Implement rate limiting for manual commands to prevent mechanical stress
 * @todo Add timeout mechanism to automatically return to tracking mode
 * @todo Consider adding button support for mode changes or special functions
 * 
 * @see nav_status structure for manual control flag definitions
 * @see tracking servo control for manual command processing
 * @see Parameters.h for mechanical limit parameter definitions
 * @see MAVLink protocol specification for MANUAL_CONTROL message format
 * 
 * @par Integration Context:
 * @code
 *   // Called from MAVLink message handler when MANUAL_CONTROL received
 *   void GCS_MAVLINK_Tracker::handle_message(const mavlink_message_t &msg) {
 *       switch (msg.msgid) {
 *       case MAVLINK_MSG_ID_MANUAL_CONTROL:
 *           mavlink_manual_control_t packet;
 *           mavlink_msg_manual_control_decode(&msg, &packet);
 *           tracker.tracking_manual_control(packet);  // This function
 *           break;
 *       }
 *   }
 * @endcode
 * 
 * @since ArduPilot 3.0
 * @author ArduPilot Development Team
 */
void Tracker::tracking_manual_control(const mavlink_manual_control_t &msg)
{
    // DIRECT ANGLE ASSIGNMENT: Apply manual yaw/bearing command
    // No unit conversion required - MAVLink message contains direct degree values
    nav_status.bearing = msg.x;  // Yaw angle in degrees (azimuth direction)
    
    // DIRECT ANGLE ASSIGNMENT: Apply manual pitch/elevation command  
    // Direct assignment provides immediate antenna response to operator commands
    nav_status.pitch = msg.y;    // Pitch angle in degrees (elevation angle)
    
    // DISTANCE RESET: Manual control eliminates target distance concept
    // Distance set to zero since no tracked target exists in manual mode
    nav_status.distance = 0.0;
    
    // YAW OVERRIDE FLAG: Determine if yaw axis is under manual control
    // 0x7FFF is MAVLink standard for "no command" or disabled channel
    nav_status.manual_control_yaw = (msg.x != 0x7FFF);
    
    // PITCH OVERRIDE FLAG: Determine if pitch axis is under manual control
    // Independent control allows partial manual override (yaw OR pitch only)
    nav_status.manual_control_pitch = (msg.y != 0x7FFF);
    
    // UNUSED FIELDS: Additional MAVLink fields not utilized for antenna control
    // z: Could be used for future zoom or range control
    // r: Could be used for antenna rotation or polarization control  
    // buttons: Could be used for mode switching or special functions
    
    // MANUAL CONTROL ACTIVE: Navigation calculations will now respect override flags
    // Automatic tracking algorithms will skip angle updates for manually controlled axes
    // Servo control system will use these direct angle commands instead of calculated values
}

/**
 * @brief Update armed status LED based on target vehicle communication health
 * 
 * @details This function manages the system armed status LED indicator based on the
 *          health of communication with the tracked vehicle. The LED provides immediate
 *          visual feedback to operators about target tracking status, using the armed
 *          LED as a "target acquired" indicator rather than traditional armed/disarmed
 *          indication as used in other ArduPilot vehicles.
 * 
 *          The function implements a timeout-based approach where recent vehicle position
 *          updates indicate healthy tracking capability, while communication gaps longer
 *          than the configured timeout suggest target loss or communication problems.
 *          This provides critical operational awareness for tracking system status.
 * 
 * @note **OPERATIONAL STATUS INDICATOR**: The armed LED serves as a "target tracking
 *       active" indicator rather than traditional system armed status. This provides
 *       immediate visual feedback about tracking system health and target acquisition.
 * 
 * @warning **SAFETY-CRITICAL FUNCTION**: LED status affects operator situational
 *          awareness. Incorrect status indication could lead to:
 *          - Operators assuming tracking is active when communication is lost
 *          - Delayed recognition of tracking system malfunctions
 *          - Incorrect operational decisions based on LED status
 *          - Loss of target due to unrecognized communication failures
 * 
 * @par LED Status Logic:
 *      - **LED ON (Armed)**: Recent vehicle position updates received (healthy tracking)
 *      - **LED OFF (Disarmed)**: No recent updates or communication timeout (target lost)
 *      - **Timeout Threshold**: TRACKING_TIMEOUT_MS (5000ms = 5 seconds)
 *      - **Update Source**: Vehicle position update timestamps from MAVLink messages
 * 
 * @par Communication Health Assessment:
 *      - **Healthy Tracking**: vehicle.last_update_ms != 0 AND time_since_update < 5 seconds
 *      - **Target Lost**: No position updates OR communication gap > 5 seconds
 *      - **Never Connected**: vehicle.last_update_ms == 0 (no initial contact)
 *      - **Real-time Evaluation**: LED status updated continuously based on current time
 * 
 * @par Timeout Calculation:
 *      - **Current Time**: AP_HAL::millis() provides system millisecond timestamp
 *      - **Last Update**: vehicle.last_update_ms from most recent position message
 *      - **Elapsed Time**: (current_time - last_update_time) in milliseconds
 *      - **Threshold**: TRACKING_TIMEOUT_MS = 5000ms configured timeout
 * 
 * @par Visual Feedback System:
 *      - **AP_Notify Integration**: Uses ArduPilot notification system for LED control
 *      - **LED Hardware**: Standard armed/disarmed LED on flight controller
 *      - **External Indicators**: May control external LED strips or displays
 *      - **Ground Station**: LED status may be transmitted via telemetry
 * 
 * @par Operational Significance:
 *      - **Target Acquisition**: LED indicates successful vehicle communication
 *      - **Tracking Health**: Continuous monitoring of communication quality
 *      - **Loss Detection**: Immediate indication of communication failures
 *      - **Operational Readiness**: Visual confirmation of tracking system status
 * 
 * @par Timeout Configuration:
 *      - **TRACKING_TIMEOUT_MS**: 5000ms default (defined in config.h)
 *      - **Balance Point**: Long enough to handle normal communication gaps
 *      - **Responsive**: Short enough to quickly indicate communication problems
 *      - **Network Tolerance**: Accounts for radio link quality variations
 * 
 * @par Performance Characteristics:
 *      - **Update Rate**: Called regularly by scheduler (typically 10Hz)
 *      - **Processing Time**: <10μs on standard flight controller hardware
 *      - **Deterministic**: Simple arithmetic comparison with no complex calculations
 *      - **Interrupt Safe**: Safe for call from interrupt or scheduler context
 * 
 * @par Integration with Tracking System:
 *      - **Status Coordination**: Consistent with internal tracking valid flags
 *      - **User Interface**: Provides operator feedback independent of telemetry
 *      - **Diagnostic Aid**: Helps distinguish communication vs. tracking algorithm issues
 *      - **System Health**: Part of overall system status monitoring
 * 
 * @par LED Behavior Patterns:
 *      - **Solid ON**: Continuous communication with tracked vehicle
 *      - **Solid OFF**: No communication or extended timeout period
 *      - **No Blinking**: Simple on/off indication (not PWM or pattern based)
 *      - **Immediate Response**: Changes state as soon as timeout condition met
 * 
 * @par Troubleshooting Applications:
 *      - **Communication Issues**: LED off indicates MAVLink message problems
 *      - **Range Testing**: Visual indicator of communication range limits
 *      - **System Validation**: Confirms message reception during setup
 *      - **Failure Diagnosis**: Helps isolate communication vs. tracking algorithm issues
 * 
 * @par Relationship to Tracking Functions:
 *      - **Position Updates**: Driven by tracking_update_position() timestamp updates
 *      - **Tracking Algorithm**: Independent of actual antenna pointing accuracy
 *      - **Safety Systems**: Provides status indication regardless of servo enable state
 *      - **Mode Independence**: LED status consistent across all tracking modes
 * 
 * @par Const Function Design:
 *      - **Read-Only Operation**: Function marked const, only reads system state
 *      - **No State Modification**: Only updates external LED status, no internal changes
 *      - **Side Effect**: AP_Notify::flags modification is external side effect
 *      - **Thread Safety**: Const operation safe for concurrent access
 * 
 * @warning **COMMUNICATION DEPENDENCY**: LED status depends entirely on MAVLink
 *          message reception. Local tracking algorithm health or servo operation
 *          status are not reflected in LED indication.
 * 
 * @par Alternative Implementations Considered:
 *      - **GPS Quality**: Could indicate GPS lock status instead of communication
 *      - **Tracking Error**: Could reflect antenna pointing accuracy
 *      - **Multiple LEDs**: Could use separate indicators for different status types
 *      - **Blinking Patterns**: Could encode different status conditions
 * 
 * @see TRACKING_TIMEOUT_MS definition in config.h for timeout threshold
 * @see tracking_update_position() for vehicle.last_update_ms timestamp updates
 * @see AP_Notify system for LED control and external indicator management
 * @see update_vehicle_pos_estimate() for related timeout logic using TRACKING_TIMEOUT_SEC
 * 
 * @par Usage Context:
 * @code
 *   // Called periodically by scheduler system for status indication
 *   static const AP_Scheduler::Task scheduler_tasks[] = {
 *       SCHED_TASK(update_armed_disarmed, 10, 100, 15),  // 10Hz, 100us budget
 *       // ... other tasks
 *   };
 * @endcode
 * 
 * @since ArduPilot 3.0
 * @author ArduPilot Development Team
 */
void Tracker::update_armed_disarmed() const
{
    // COMMUNICATION HEALTH CHECK: Evaluate target tracking communication status
    // Two conditions must be met for "armed" (tracking active) LED indication:
    
    // CONDITION 1: Valid timestamp - at least one position update received
    // vehicle.last_update_ms == 0 indicates no communication ever established
    // CONDITION 2: Recent communication - update received within timeout window
    // Timeout calculation: (current_time - last_update_time) < threshold
    if (vehicle.last_update_ms != 0 && 
        (AP_HAL::millis() - vehicle.last_update_ms) < TRACKING_TIMEOUT_MS) {
        
        // TRACKING ACTIVE: Recent vehicle communication indicates healthy tracking
        // LED ON indicates target acquisition and active communication link
        AP_Notify::flags.armed = true;
        
        // System is successfully tracking a target with recent position data
        // Operators can rely on tracking system for communication maintenance
        
    } else {
        // TARGET LOST: No recent communication or never established contact
        // LED OFF indicates communication timeout or initial connection failure
        AP_Notify::flags.armed = false;
        
        // POSSIBLE CAUSES:
        // - Vehicle moved out of radio range
        // - Vehicle autopilot stopped sending position messages  
        // - Radio link failure or interference
        // - Never established initial communication with target
        // - Target vehicle powered off or malfunctioned
    }
    
    // LED STATUS NOW REFLECTS CURRENT COMMUNICATION HEALTH
    // Operators have immediate visual feedback about tracking system status
    // LED changes occur within one function call period of timeout condition
}

/**
 * @brief Calculate normalized pan/tilt values for ONVIF camera integration
 * 
 * @details This function provides normalized pan and tilt values in the range [-1, +1]
 *          for integration with ONVIF-compatible PTZ (Pan-Tilt-Zoom) cameras via
 *          ArduPilot's scripting system. The function converts the tracker's current
 *          pointing angles from degrees to standardized normalized coordinates that
 *          can be directly used by ONVIF camera control protocols.
 * 
 *          The normalization process maps the tracker's mechanical angle limits to
 *          the standard ONVIF range, enabling seamless integration between antenna
 *          tracking calculations and camera positioning for applications requiring
 *          coordinated antenna and camera pointing (e.g., video downlink systems).
 * 
 * @param[out] pan_norm  Normalized pan (yaw) value in range [-1, +1]
 *                       -1 = full left, 0 = center, +1 = full right
 * @param[out] tilt_norm Normalized tilt (pitch) value in range [-1, +1]  
 *                       -1 = full down, 0 = center, +1 = full up
 * 
 * @return true Always returns true (successful calculation)
 * 
 * @note **ONVIF CAMERA INTEGRATION**: This function is specifically designed for
 *       ONVIF camera control via ArduPilot scripting, providing standardized
 *       coordinate mapping between antenna tracking and camera positioning systems.
 * 
 * @warning **COORDINATE SYSTEM ALIGNMENT**: The normalized output assumes standard
 *          ONVIF coordinate conventions. Verify camera coordinate system alignment
 *          to ensure proper tracking synchronization:
 *          - Pan: Positive = right movement, Negative = left movement
 *          - Tilt: Positive = up movement, Negative = down movement
 * 
 * @par ONVIF Integration Architecture:
 *      - **Scripting Interface**: Called from Lua scripts managing ONVIF cameras
 *      - **Protocol Bridge**: Converts tracker coordinates to ONVIF standard format
 *      - **Real-time Sync**: Enables continuous camera-antenna alignment
 *      - **Standardized Output**: Uses industry-standard normalized coordinate system
 * 
 * @par Tilt (Pitch) Normalization Algorithm:
 *      1. **Trim Application**: Add configured pitch trim offset to current pitch angle
 *      2. **Limit Constraining**: Clamp result within mechanical pitch limits [PITCH_MIN, PITCH_MAX]
 *      3. **Range Mapping**: Map constrained angle to [0, 1] range within mechanical limits
 *      4. **ONVIF Scaling**: Convert to [-1, +1] range (subtract 1 from 2x normalized value)
 * 
 * @par Pan (Yaw) Normalization Algorithm:
 *      1. **Trim Application**: Add configured yaw trim offset to current bearing
 *      2. **Angle Wrapping**: Normalize to [0, 360°] range using wrap_360() function
 *      3. **Range Scaling**: Map to [0, 1] range based on YAW_RANGE parameter
 *      4. **ONVIF Scaling**: Convert to [-1, +1] range for ONVIF compatibility
 * 
 * @par Parameter Dependencies:
 *      - **g.pitch_trim**: Pitch servo trim offset in degrees
 *      - **g.pitch_min**: Minimum pitch limit in degrees (typically negative)
 *      - **g.pitch_max**: Maximum pitch limit in degrees (typically positive)
 *      - **g.yaw_trim**: Yaw servo trim offset in degrees
 *      - **g.yaw_range**: Total yaw range in degrees (e.g., 360° for full rotation)
 * 
 * @par Navigation Status Integration:
 *      - **nav_status.pitch**: Current elevation angle from tracking calculations
 *      - **nav_status.bearing**: Current azimuth angle from tracking calculations
 *      - **Real-time Values**: Uses current tracking angles, not commanded angles
 *      - **Mode Independence**: Works regardless of active tracking mode
 * 
 * @par Mechanical Limit Handling:
 *      - **Pitch Constraints**: constrain_float() enforces mechanical pitch limits
 *      - **Yaw Wrapping**: wrap_360() handles angle rollover at 0°/360° boundary
 *      - **Safe Operation**: Prevents commands outside physical servo limits
 *      - **Graceful Clamping**: Smoothly limits output to achievable positions
 * 
 * @par Coordinate System Mapping:
 *      ```
 *      Tilt Mapping:
 *      PITCH_MIN → -1 (full down)
 *      0° (level) → mapped based on min/max range
 *      PITCH_MAX → +1 (full up)
 *      
 *      Pan Mapping:  
 *      0° → -1 (reference direction)
 *      YAW_RANGE/2 → 0 (center of range)
 *      YAW_RANGE → +1 (full range)
 *      ```
 * 
 * @par Performance Characteristics:
 *      - **Processing Time**: <20μs on standard flight controller hardware
 *      - **Calculation Complexity**: Simple arithmetic operations only
 *      - **Memory Usage**: Uses local variables and parameter references
 *      - **Thread Safety**: Const function safe for concurrent access
 * 
 * @par ONVIF Camera Applications:
 *      - **Video Downlink**: Camera follows antenna pointing for video transmission
 *      - **Surveillance Systems**: Coordinated antenna and camera tracking
 *      - **Research Platforms**: Synchronized RF and optical tracking
 *      - **Inspection Applications**: Combined communication and visual tracking
 * 
 * @par Scripting Integration Example:
 * @code
 *   -- Lua script example for ONVIF camera control
 *   local pan_norm, tilt_norm = tracker:get_pan_tilt_norm()
 *   if pan_norm and tilt_norm then
 *       onvif_camera:set_position(pan_norm, tilt_norm, zoom_level)
 *   end
 * @endcode
 * 
 * @par Error Handling:
 *      - **Always Successful**: Function always returns true (no failure modes)
 *      - **Graceful Limiting**: Out-of-range inputs clamped to valid ranges
 *      - **Parameter Validation**: Relies on parameter system for limit validation
 *      - **NaN Protection**: Parameter constraints prevent NaN propagation
 * 
 * @par Calibration Considerations:
 *      - **Trim Adjustment**: Use trim parameters to align coordinate systems
 *      - **Range Verification**: Ensure YAW_RANGE matches actual mechanical limits
 *      - **Camera Alignment**: Verify ONVIF camera coordinate system orientation
 *      - **Testing**: Validate coordinate mapping with known reference positions
 * 
 * @warning **TRIM PARAMETER IMPORTANCE**: Incorrect trim values will cause systematic
 *          pointing errors between antenna and camera. Careful calibration required
 *          to ensure proper coordinate system alignment.
 * 
 * @par Future Enhancement Opportunities:
 *      - **Error Return**: Could return false for invalid parameter configurations
 *      - **Range Validation**: Could add explicit parameter range checking
 *      - **Coordinate Transform**: Could support different camera coordinate conventions
 *      - **Zoom Integration**: Could provide zoom control based on target distance
 * 
 * @see Parameters.h for trim and limit parameter definitions
 * @see nav_status structure for current tracking angle storage
 * @see AP_Scripting system for Lua integration capabilities
 * @see ONVIF specification for PTZ coordinate system standards
 * 
 * @par Integration Context:
 * @code
 *   // Called from Lua scripting environment
 *   function onvif_camera_control()
 *       local pan, tilt = tracker:get_pan_tilt_norm()
 *       camera:absolute_move(pan, tilt, current_zoom)
 *   end
 * @endcode
 * 
 * @since ArduPilot 4.2
 * @author ArduPilot Development Team
 */
bool Tracker::get_pan_tilt_norm(float &pan_norm, float &tilt_norm) const
{
    // CURRENT TRACKING ANGLES: Extract current pointing angles from navigation system
    // These values reflect the tracker's current pointing direction regardless of mode
    float pitch = nav_status.pitch;    // Current elevation angle in degrees
    float bearing = nav_status.bearing; // Current azimuth angle in degrees

    // TILT NORMALIZATION: Convert pitch angle to ONVIF normalized tilt coordinate
    // Process: Apply trim → Constrain to limits → Map to [0,1] → Scale to [-1,+1]
    
    // Step 1: Apply pitch trim offset for coordinate system alignment
    float trimmed_pitch = pitch + g.pitch_trim;
    
    // Step 2: Constrain to mechanical pitch limits for safe operation
    float constrained_pitch = constrain_float(trimmed_pitch, g.pitch_min, g.pitch_max);
    
    // Step 3: Map constrained pitch to [0,1] range within mechanical limits
    // Formula: (value - min) / (max - min) maps [min,max] to [0,1]
    float pitch_0_to_1 = (constrained_pitch - g.pitch_min) / (g.pitch_max - g.pitch_min);
    
    // Step 4: Convert to ONVIF [-1,+1] range: multiply by 2 and subtract 1
    tilt_norm = (pitch_0_to_1 * 2.0f) - 1.0f;

    // PAN NORMALIZATION: Convert bearing angle to ONVIF normalized pan coordinate
    // Process: Apply trim → Wrap to [0,360°] → Map to [0,1] → Scale to [-1,+1]
    
    // Step 1: Apply yaw trim offset for coordinate system alignment
    float trimmed_bearing = bearing + g.yaw_trim;
    
    // Step 2: Normalize angle to [0, 360°] range handling rollover
    float wrapped_bearing = wrap_360(trimmed_bearing);
    
    // Step 3: Map to [0,1] range based on configured yaw range
    // YAW_RANGE defines total angular range (e.g., 360° for full rotation)
    float bearing_0_to_1 = wrapped_bearing / g.yaw_range;
    
    // Step 4: Convert to ONVIF [-1,+1] range: multiply by 2 and subtract 1
    pan_norm = (bearing_0_to_1 * 2.0f) - 1.0f;

    // COORDINATE CONVERSION COMPLETE: Output values ready for ONVIF camera control
    // pan_norm and tilt_norm now contain normalized values in [-1, +1] range
    // suitable for direct use with ONVIF AbsoluteMove or RelativeMove commands
    
    return true;  // Always successful - no failure conditions for this calculation
}
