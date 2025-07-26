# ArduPlane Sensor Interface API Documentation

## Overview

The ArduPlane sensor subsystem provides comprehensive interfaces for airspeed, altitude, attitude, and position sensing with integrated health monitoring, calibration procedures, and redundancy management. The sensor API ensures safe flight operations through continuous monitoring, automatic sensor switching, and sophisticated sensor fusion algorithms.

### Core Sensor Categories

- **Attitude Sensors**: IMU (Inertial Measurement Unit) processing for roll, pitch, yaw estimation
- **Altitude Sensors**: Barometric pressure, GPS altitude, and rangefinder integration
- **Airspeed Sensors**: Pitot tube measurement and synthetic airspeed generation
- **Position Sensors**: GPS, rangefinder, and terrain awareness systems

### Safety-Critical Features

- **Automatic sensor failover** for redundant configurations
- **Health monitoring** with real-time status reporting
- **Calibration validation** and drift detection
- **Sensor fusion** through Extended Kalman Filter (EKF) integration

## Architecture Overview

```mermaid
graph TB
    subgraph "Sensor Input Layer"
        A[IMU Sensors<br/>Gyroscope & Accelerometer]
        B[GPS Receivers<br/>Primary & Secondary]
        C[Barometric Pressure<br/>MS5611/MS5837]
        D[Airspeed Sensor<br/>Pitot Tube/DLVR]
        E[Rangefinder<br/>LiDAR/Sonar]
        F[Magnetometer<br/>Compass]
    end
    
    subgraph "ArduPlane Sensor Processing"
        G[read_rangefinder<br/>Rangefinder Management]
        H[relative_ground_altitude<br/>Altitude Fusion]
        I[calc_speed_scaler<br/>Airspeed Processing]
        J[stabilize<br/>Attitude Control]
    end
    
    subgraph "Sensor Fusion & Health"
        K[EKF State Estimator<br/>Multi-sensor Fusion]
        L[Health Monitoring<br/>Sensor Status]
        M[Calibration Management<br/>Bias & Scale Factors]
        N[Redundancy Manager<br/>Automatic Switching]
    end
    
    subgraph "Flight Control Integration"
        O[Attitude Controller<br/>Roll/Pitch/Yaw]
        P[Altitude Controller<br/>TECS Integration]
        Q[Navigation Controller<br/>L1 Guidance]
        R[Safety Systems<br/>Failsafe Triggers]
    end
    
    A --> G
    B --> H
    C --> H
    D --> I
    E --> G
    F --> J
    
    G --> K
    H --> K
    I --> K
    J --> K
    
    K --> L
    K --> M
    K --> N
    
    L --> O
    M --> P
    N --> Q
    K --> R
    
    O --> S[Actuator Outputs]
    P --> S
    Q --> S
    R --> S
```

## Rangefinder API

### Core Rangefinder Functions

#### read_rangefinder()

```cpp
/**
 * @brief Read rangefinder sensor and update terrain height estimates
 * 
 * @details Updates rangefinder measurements for terrain following and landing operations.
 *          Manages rangefinder power state based on estimated altitude above ground.
 *          Integrates with terrain database when available for enhanced accuracy.
 * 
 * @note Called at main loop frequency (typically 50-400Hz)
 * @warning Rangefinder accuracy degrades significantly above maximum sensor range
 * 
 * @see rangefinder_height_update() for sensor validation and correction procedures
 * @see relative_ground_altitude() for altitude source selection logic
 */
void Plane::read_rangefinder(void);
```

**Implementation Details:**
- **Power Management**: Automatically enables rangefinder during low-altitude flight
- **Terrain Integration**: Uses terrain database when available, falls back to barometric altitude
- **Landing Support**: Special handling during landing phase with target altitude consideration
- **Update Sequence**: Calls `rangefinder.update()` followed by `rangefinder_height_update()`

**Source Reference**: `ArduPlane/sensors.cpp:9-36`

#### rangefinder_height_update()

```cpp
/**
 * @brief Update rangefinder height estimation with attitude correction and validation
 * 
 * @details Processes raw rangefinder distance measurements, applies attitude corrections,
 *          validates sensor health, and manages engagement/disengagement logic for
 *          precision landing operations.
 * 
 * @note Requires 10 consecutive valid readings before rangefinder engagement
 * @warning Readings that change by >20% of full range reset validation counter
 * @warning Correction changes >30m trigger automatic rangefinder disengagement
 * 
 * Algorithm Steps:
 * 1. Attitude correction using DCM rotation matrix
 * 2. Terrain height correction for landing approach
 * 3. Health validation with statistical filtering
 * 4. Low-pass filtering of correction factors (α=0.2)
 */
void Plane::rangefinder_height_update(void);
```

**Health Monitoring Logic:**
- **Range Validation**: Must be actively pointing at ground (positive Z-axis)
- **Consistency Check**: Minimum 5% variation from initial reading required
- **Engagement Criteria**: 10 consecutive good samples within statistical bounds
- **Disengagement Triggers**: Large correction changes or invalid readings

**Source Reference**: `ArduPlane/altitude.cpp:720-831`

#### rangefinder_use()

```cpp
/**
 * @brief Determine if rangefinder should be used for specific flight operation
 * 
 * @details Evaluates RANGEFINDER_LANDING parameter and current flight context
 *          to determine appropriate rangefinder usage for different phases of flight.
 * 
 * @param[in] use_rangefinder Requested usage context (TAKEOFF_LANDING, ALL, etc.)
 * @return true if rangefinder should be used for specified operation
 * 
 * @note ALL flag overrides specific usage flags when set
 * @warning Improper rangefinder configuration can cause landing approach errors
 * 
 * Usage Contexts:
 * - TAKEOFF_LANDING: Precision landing and takeoff obstacle avoidance
 * - ALL: Continuous terrain following throughout flight
 * - NONE: Disable rangefinder usage (emergency override)
 */
bool Plane::rangefinder_use(enum RangeFinderUse use_rangefinder) const;
```

**Parameter Integration:**
- **RNGFND_LANDING**: Bitmask controlling rangefinder usage phases
- **Flight Stage Awareness**: Different behavior for takeoff, cruise, and landing
- **Safety Overrides**: Emergency disable capability for sensor failures

**Source Reference**: `ArduPlane/altitude.cpp:169-180`

## Altitude Sensor API

### Multi-Source Altitude Fusion

#### relative_ground_altitude()

```cpp
/**
 * @brief Calculate relative altitude above ground using best available sensor
 * 
 * @details Hierarchical altitude source selection providing robust ground clearance
 *          estimation for terrain following, obstacle avoidance, and landing operations.
 *          Integrates multiple altitude sources with intelligent fallback logic.
 * 
 * @param[in] use_rangefinder Rangefinder usage policy for current operation
 * @param[in] use_terrain_if_available Enable terrain database integration
 * @return Altitude above ground in meters (negative indicates below reference)
 * 
 * @note Priority order: External HAGL → Rangefinder → Terrain DB → Barometric
 * @warning Negative altitudes during VTOL landing indicate sensor malfunction
 * 
 * Altitude Source Priority:
 * 1. External HAGL (MAV_CMD_SET_HAGL) - Highest accuracy
 * 2. Validated rangefinder measurements - Medium accuracy, high update rate
 * 3. Terrain database with GPS position - Medium accuracy, requires terrain data
 * 4. Barometric altitude relative to home - Lowest accuracy, always available
 */
float Plane::relative_ground_altitude(enum RangeFinderUse use_rangefinder, 
                                     bool use_terrain_if_available);
```

**Sensor Fusion Logic:**
```mermaid
flowchart TD
    A[relative_ground_altitude Request] --> B{External HAGL Available?}
    B -->|Yes| C[Return External HAGL]
    B -->|No| D{Rangefinder Valid & In Range?}
    D -->|Yes| E[Return Rangefinder Height]
    D -->|No| F{VTOL Landing & Out of Range Low?}
    F -->|Yes| G[Return 0.0m - Ground Contact]
    F -->|No| H{Terrain Database Available?}
    H -->|Yes| I[Return Terrain Height]
    H -->|No| J{VTOL Landing Descent?}
    J -->|Yes| K[Return Height Above Target]
    J -->|No| L[Return Relative Barometric Altitude]
    
    style C fill:#90EE90
    style E fill:#90EE90
    style G fill:#FFB6C1
    style I fill:#E6E6FA
    style K fill:#E6E6FA
    style L fill:#F0E68C
```

**Source Reference**: `ArduPlane/altitude.cpp:118-164`

#### Target Altitude Management

#### set_target_altitude_current()

```cpp
/**
 * @brief Set target altitude to current vehicle altitude for altitude hold operations
 * 
 * @details Initializes altitude controller with current position as reference,
 *          enables terrain following if available, and resets altitude slope offsets.
 *          Used when entering altitude hold modes like CRUISE or LOITER.
 * 
 * @note Automatically enables terrain following if terrain database available
 * @warning Terrain following disabled if terrain altitude unknown during initialization
 * 
 * Initialization Sequence:
 * 1. Record current AMSL altitude as target
 * 2. Reset any existing altitude slope offsets
 * 3. Attempt terrain altitude acquisition if terrain following enabled
 * 4. Set terrain following flags based on successful altitude acquisition
 */
void Plane::set_target_altitude_current(void);
```

**Terrain Following Integration:**
- **Terrain Database**: Uses AP_Terrain for ground-relative altitude tracking
- **Mode Dependency**: Terrain following enabled based on flight mode configuration
- **Fallback Handling**: Graceful degradation to barometric altitude when terrain unavailable

**Source Reference**: `ArduPlane/altitude.cpp:198-220`

#### calc_altitude_error_cm()

```cpp
/**
 * @brief Calculate altitude error for TECS controller integration
 * 
 * @details Computes difference between target and current altitude, accounting for
 *          terrain following mode, lookahead adjustments, and rangefinder corrections.
 *          Provides error signal for Total Energy Control System (TECS).
 * 
 * @return Altitude error in centimeters (positive = need to climb)
 * 
 * @note Includes terrain lookahead compensation for improved terrain following
 * @warning Large altitude errors may indicate GPS/terrain database failures
 * 
 * Error Calculation:
 * - Terrain Mode: target_terrain_alt + lookahead - current_terrain_alt
 * - Barometric Mode: target_amsl_alt - adjusted_current_alt
 */
int32_t Plane::calc_altitude_error_cm(void);
```

**TECS Integration:**
- **Energy Management**: Provides altitude error for airspeed/altitude coordination
- **Lookahead Compensation**: Anticipates terrain changes for smooth flight
- **Rangefinder Correction**: Incorporates precision landing adjustments

**Source Reference**: `ArduPlane/altitude.cpp:385-395`

### Altitude Safety Systems

#### check_fbwb_altitude()

```cpp
/**
 * @brief Enforce altitude limits in FLY_BY_WIRE_B and similar modes
 * 
 * @details Applies configured altitude floors and ceilings to prevent terrain
 *          impact and airspace violations. Integrates with fence system and
 *          cruise altitude floor parameters for comprehensive altitude protection.
 * 
 * @note Called continuously during altitude-controlled flight modes
 * @warning Altitude limits take precedence over pilot inputs in FBWB mode
 * 
 * Safety Enforcement:
 * - FENCE_ALT_MIN: Minimum safe altitude above terrain/home
 * - FENCE_ALT_MAX: Maximum altitude ceiling for airspace compliance
 * - CRUISE_ALT_FLOOR: Minimum altitude for cruise flight operations
 * - Terrain following integration for ground-relative limits
 */
void Plane::check_fbwb_altitude(void);
```

**Safety Parameters:**
- **FENCE_ALT_MIN**: Hard minimum altitude limit with safety margin
- **FENCE_ALT_MAX**: Hard maximum altitude limit for airspace restrictions
- **Terrain Adaptation**: Automatically adjusts limits for terrain following operations

**Source Reference**: `ArduPlane/altitude.cpp:400-450`

## Airspeed Sensor API

### Speed Calculation and Scaling

#### calc_speed_scaler()

```cpp
/**
 * @brief Calculate speed scaling factor for control surface authority adjustment
 * 
 * @details Computes dynamic scaling factor to adjust PID controller gains based on
 *          current airspeed relative to configured operating speeds. Higher speeds
 *          require less surface movement, lower speeds require more aggressive control.
 * 
 * @return Speed scaling factor (0.5-2.0 typical range)
 * 
 * @note Records highest airspeed achieved when armed for performance monitoring
 * @warning Extreme scaling values indicate airspeed sensor malfunction or misconfiguration
 * 
 * Scaling Algorithm:
 * - Base scaling: SCALING_SPEED / current_airspeed
 * - Minimum bound: MAX(0.5, SCALING_SPEED / (2.0 * AIRSPEED_MAX))
 * - Maximum bound: MIN(2.0, SCALING_SPEED / (0.7 * AIRSPEED_MIN))
 * - Special VTOL handling for low-speed flight protection
 */
float Plane::calc_speed_scaler(void);
```

**Airspeed Source Priority:**
1. **Primary**: Validated airspeed sensor reading with temperature compensation
2. **Synthetic**: Throttle-based estimation using `sqrt(THROTTLE_CRUISE / throttle_out)`
3. **Fallback**: Unit scaling (1.0) when disarmed or no estimate available

**VTOL Integration:**
- **Low Speed Protection**: Prevents surface instability during transition
- **Integrator Decay**: Resets PID integrators to prevent wind-up
- **Threshold Management**: 50% of minimum airspeed triggers protective scaling

**Source Reference**: `ArduPlane/Attitude.cpp:8-58`

### Synthetic Airspeed Generation

When physical airspeed sensors are unavailable, ArduPlane generates synthetic airspeed estimates:

```cpp
/**
 * @brief Generate synthetic airspeed estimate from throttle and GPS data
 * 
 * @details Fallback airspeed calculation using throttle position and ground speed
 *          when pitot tube sensors are unavailable or failed. Provides reasonable
 *          control scaling for emergency operations and basic flight control.
 * 
 * @note Accuracy limited compared to direct airspeed measurement
 * @warning Not suitable for precision operations or challenging weather conditions
 * 
 * Synthetic Calculation:
 * speed_scaler = sqrt(THROTTLE_CRUISE / current_throttle_output)
 * Constrained to [0.6, 1.67] for stability
 */
```

**Limitations and Considerations:**
- **Wind Sensitivity**: No direct wind speed compensation
- **Throttle Dependency**: Assumes linear throttle-to-speed relationship
- **Stability Constraints**: Tighter scaling bounds for safety

## Attitude Sensor API

### Attitude Control Integration

#### stabilize()

```cpp
/**
 * @brief Main attitude stabilization function coordinating all control axes
 * 
 * @details Orchestrates roll, pitch, and yaw stabilization with mode-specific
 *          behavior, integrator management, and transition coordination. Provides
 *          unified interface for attitude control across all flight modes.
 * 
 * @note Called at main control loop frequency (typically 400Hz)
 * @warning Attitude controller reset required after extended periods without updates
 * 
 * Control Sequence:
 * 1. VTOL transition coordination (if applicable)
 * 2. Controller reset logic after extended downtime
 * 3. Mode-specific attitude control execution
 * 4. Integrator management and reset conditions
 */
void Plane::stabilize();
```

**Integrator Reset Logic:**
- **Low Altitude**: Below 5 meters with minimal climb rate
- **Zero Throttle**: Throttle input at minimum position
- **Low Ground Speed**: Less than 3 m/s ground speed
- **Steering Reset**: Additional steering integrator reset below 1 m/s

**Source Reference**: `ArduPlane/Attitude.cpp:391-453`

#### stabilize_roll()

```cpp
/**
 * @brief Roll axis stabilization with inverted flight support
 * 
 * @details Computes roll control surface deflection to achieve commanded roll angle,
 *          handles inverted flight operations, and coordinates with VTOL systems
 *          when applicable. Integrates speed scaling for airspeed-dependent control.
 * 
 * @note Inverted flight requires 180° roll offset and special wrap handling
 * @warning Rapid roll commands at low airspeed can cause departure from controlled flight
 * 
 * Inverted Flight Handling:
 * - Add 18000 centidegrees (180°) to commanded roll
 * - Adjust for roll sensor wrap-around at ±180°
 * - Maintain consistent PID error calculation
 */
void Plane::stabilize_roll();
```

**Roll Control Features:**
- **Speed Scaling**: Automatic control gain adjustment based on airspeed
- **Inverted Support**: Full aerobatic capability with proper angle handling
- **Integrator Control**: Selective disable during manual stick input
- **Ground Suppression**: Optional PID suppression during ground operations

**Source Reference**: `ArduPlane/Attitude.cpp:111-125`

#### stabilize_pitch()

```cpp
/**
 * @brief Pitch axis stabilization with trim and throttle compensation
 * 
 * @details Manages elevator control for pitch attitude with automatic trim
 *          adjustment, throttle-to-pitch compensation, and special handling
 *          for takeoff and landing operations.
 * 
 * @note Includes automatic pitch trim and throttle-induced pitch compensation
 * @warning Forced landing pitch during manual flare overrides normal control
 * 
 * Pitch Control Elements:
 * - Base commanded pitch from navigation system
 * - Static pitch trim (PTCH_TRIM_DEG parameter)
 * - Dynamic throttle compensation (KFF_THROTTLE_TO_PITCH)
 * - Landing flare pitch override when conditions met
 */
void Plane::stabilize_pitch();
```

**Pitch Compensation:**
- **Trim Integration**: Static pitch offset for balanced flight
- **Throttle Coupling**: Compensates for thrust-induced pitch moments
- **Flare Override**: Manual landing flare with pitch limit enforcement
- **Takeoff Hold**: Special tail-down hold during automatic takeoff

**Source Reference**: `ArduPlane/Attitude.cpp:166-232`

#### stabilize_yaw()

```cpp
/**
 * @brief Yaw axis control with ground steering and coordinated flight modes
 * 
 * @details Manages rudder and steering outputs for coordinated flight, ground
 *          steering during taxi and landing rollout, and heading hold operations.
 *          Automatically switches between flight and ground steering modes.
 * 
 * @note Ground steering automatically engages below GROUND_STEER_ALT with neutral roll
 * @warning Ground steering disabled during landing approach for safety
 * 
 * Yaw Control Modes:
 * 1. Coordinated Flight: Standard aerodynamic coordination
 * 2. Ground Steering: Directional control during ground operations
 * 3. Course Hold: Heading lock during flare and specific flight phases
 */
void Plane::stabilize_yaw();
```

**Ground Steering Logic:**
- **Altitude Threshold**: GROUND_STEER_ALT parameter defines activation altitude
- **Roll Input Check**: Requires neutral roll input for activation
- **Landing Integration**: Special handling during flare and rollout phases
- **Dual Output**: Separate rudder and steering channel management

**Source Reference**: `ArduPlane/Attitude.cpp:329-386`

## Sensor Health Monitoring

### Health Check Framework

```mermaid
sequenceDiagram
    participant SM as Sensor Manager
    participant HS as Health System
    participant EKF as Extended Kalman Filter
    participant FC as Flight Controller
    participant GCS as Ground Control Station
    
    Note over SM,GCS: Continuous Health Monitoring Cycle
    
    loop Every Control Loop (400Hz)
        SM->>HS: Update Sensor Status
        HS->>HS: Evaluate Health Metrics
        HS->>EKF: Report Sensor Quality
        
        alt Sensor Degradation Detected
            HS->>FC: Trigger Sensor Failover
            FC->>SM: Switch to Backup Sensor
            SM->>GCS: Report Sensor Status Change
        else Sensor Failure Detected
            HS->>FC: Trigger Failsafe Mode
            FC->>GCS: Send Critical Alert
            FC->>FC: Execute Emergency Procedures
        else Normal Operation
            HS->>EKF: Continue Normal Processing
        end
    end
    
    Note over SM,GCS: Health monitoring ensures flight safety through early detection and automatic recovery
```

### Sensor Validation Algorithms

#### IMU Health Monitoring
- **Accelerometer Consistency**: Cross-axis correlation and vibration analysis
- **Gyroscope Stability**: Bias drift detection and temperature compensation
- **Sample Rate Validation**: Ensures consistent timing for control loop integration

#### GPS Health Assessment
- **Satellite Count**: Minimum satellite requirements for navigation accuracy
- **HDOP Monitoring**: Horizontal dilution of precision threshold enforcement
- **Position Consistency**: Cross-validation between multiple GPS receivers

#### Barometer Health Checks
- **Pressure Stability**: Monitors for sudden pressure changes indicating sensor failure
- **Temperature Compensation**: Validates temperature-corrected readings
- **Altitude Consistency**: Compares with GPS altitude for gross error detection

#### Rangefinder Validation
- **Range Consistency**: Statistical analysis of reading variations
- **Attitude Correction**: Validates corrected distance measurements
- **Engagement Logic**: Multi-sample validation before trusted usage

## Safety-Critical Considerations

### Sensor Failure Modes

| Sensor Type | Failure Mode | Detection Method | Recovery Action |
|-------------|--------------|------------------|------------------|
| **IMU** | Accelerometer drift | Statistical analysis | Switch to backup IMU |
| **GPS** | Signal loss | Satellite count/HDOP | Position hold or RTL |
| **Barometer** | Pressure sensor fault | Consistency checking | GPS altitude fallback |
| **Airspeed** | Pitot blockage | Speed validation | Synthetic airspeed mode |
| **Rangefinder** | Out of range/invalid | Range validation | Barometric altitude |
| **Compass** | Magnetic interference | Deviation analysis | GPS heading backup |

### Critical Parameters and Safety Ranges

#### Attitude Control Parameters
```cpp
/**
 * @warning Critical attitude control parameters affecting flight safety
 * 
 * ROLL_LIMIT_DEG: Maximum roll angle (15-60°)
 *   - Too low: Reduces maneuverability and wind handling
 *   - Too high: Risk of departure from controlled flight
 *   - Recommended: 45° for most aircraft, 25° for training
 * 
 * PTCH_LIM_MAX_DEG: Maximum nose-up pitch (5-45°)
 *   - Too low: Limits climb performance and stall recovery
 *   - Too high: Risk of stall and loss of control
 *   - Recommended: 20-30° based on aircraft performance
 * 
 * PTCH_LIM_MIN_DEG: Maximum nose-down pitch (-45 to -5°)
 *   - Too shallow: Limits descent capability
 *   - Too steep: Risk of excessive speed and structural damage
 *   - Recommended: -25° for normal operations
 */
```

#### Sensor Timeout Values
```cpp
/**
 * @warning Sensor timeout parameters critical for failsafe operation
 * 
 * GPS_TIMEOUT: Maximum time without GPS update (1-10 seconds)
 *   - Too short: False failsafe triggers from temporary signal loss
 *   - Too long: Delayed response to actual GPS failure
 *   - Recommended: 5 seconds for most operations
 * 
 * RANGEFINDER_TIMEOUT: Rangefinder data validity period (0.1-5 seconds)
 *   - Short timeout ensures fresh data for landing operations
 *   - Long timeout may use stale data for critical decisions
 *   - Recommended: 1 second for landing operations
 */
```

### Failsafe Integration

The sensor subsystem integrates closely with ArduPlane's comprehensive failsafe framework:

#### Pre-arm Safety Checks
- **IMU Calibration**: Verifies accelerometer and gyroscope calibration status
- **Compass Calibration**: Validates magnetic declination and interference levels
- **GPS Lock**: Ensures adequate satellite coverage and position accuracy
- **Airspeed Calibration**: Confirms pitot tube calibration and sensor health
- **Sensor Redundancy**: Verifies backup sensor availability and status

#### In-flight Monitoring
- **Continuous Health Assessment**: Real-time sensor validation and quality metrics
- **Automatic Failover**: Seamless switching to backup sensors when primary fails
- **Performance Degradation**: Gradual mode restriction as sensor quality decreases
- **Emergency Procedures**: Automatic activation of emergency landing or RTL modes

## Integration Examples

### Basic Sensor Reading
```cpp
// Example: Reading altitude with automatic source selection
float current_altitude = plane.relative_ground_altitude(
    RangeFinderUse::TAKEOFF_LANDING,  // Use rangefinder for precision operations
    true                              // Enable terrain database integration
);

// Validate altitude reading
if (current_altitude < -10.0f) {
    // Negative altitude indicates potential sensor error
    gcs().send_text(MAV_SEVERITY_WARNING, "Altitude sensor error detected");
    // Trigger sensor health check or failsafe procedure
}
```

### Airspeed-Based Control Scaling
```cpp
// Example: Applying speed scaling to control outputs
float speed_scaler = plane.calc_speed_scaler();

// Apply scaling to PID controllers
float roll_output = rollController.get_servo_out(
    nav_roll_cd - ahrs.roll_sensor,  // Roll error in centidegrees
    speed_scaler,                    // Airspeed-based scaling
    false,                           // Enable integrator
    !ground_mode                     // Ground suppression logic
);
```

### Multi-Sensor Altitude Fusion
```cpp
// Example: Comprehensive altitude management
void update_altitude_control() {
    // Update target altitude based on flight mode
    plane.adjust_altitude_target();
    
    // Get altitude error for TECS controller
    int32_t altitude_error_cm = plane.calc_altitude_error_cm();
    
    // Apply altitude limits and safety checks
    plane.check_fbwb_altitude();
    
    // Provide error to TECS for throttle/elevator coordination
    TECS_controller.set_altitude_error(altitude_error_cm * 0.01f);
}
```

## Related Documentation

- **[Navigation API](navigation.md)**: L1 guidance controller and waypoint navigation
- **[Safety Systems API](safety_systems.md)**: Failsafe mechanisms and emergency procedures
- **[Flight Modes API](flight_modes.md)**: Mode-specific sensor requirements and behaviors
- **[Parameters API](parameters.md)**: Sensor configuration parameters and tuning guides

## Source Code References

| API Function | Source File | Line Range | Description |
|--------------|-------------|------------|-------------|
| `read_rangefinder()` | `ArduPlane/sensors.cpp` | 9-36 | Main rangefinder reading function |
| `relative_ground_altitude()` | `ArduPlane/altitude.cpp` | 118-164 | Multi-source altitude fusion |
| `calc_speed_scaler()` | `ArduPlane/Attitude.cpp` | 8-58 | Airspeed-based control scaling |
| `stabilize()` | `ArduPlane/Attitude.cpp` | 391-453 | Main attitude control coordinator |
| `rangefinder_height_update()` | `ArduPlane/altitude.cpp` | 720-831 | Rangefinder validation and correction |
| `set_target_altitude_current()` | `ArduPlane/altitude.cpp` | 198-220 | Altitude hold initialization |
| `calc_altitude_error_cm()` | `ArduPlane/altitude.cpp` | 385-395 | TECS altitude error calculation |

---

*This documentation is automatically generated from ArduPlane source code. Last updated: Version 4.5.0-dev*