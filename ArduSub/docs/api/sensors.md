# ArduSub Sensor Integration API Reference

## Overview

The ArduSub sensor integration system provides comprehensive underwater sensor management optimized for submarine operations. The sensor framework handles depth measurements, leak detection, inertial navigation, magnetic heading, GPS positioning (when surfaced), and obstacle detection through specialized algorithms designed for the underwater environment.

**Source Files:**
- `ArduSub/sensors.cpp` - Primary sensor reading and processing methods
- `ArduSub/AP_State.cpp` - Sensor state management
- `ArduSub/inertia.cpp` - Inertial navigation and position estimation
- `libraries/AP_LeakDetector/` - Leak detection subsystem
- `libraries/AP_Baro/` - Barometric pressure and depth sensors
- `libraries/AP_InertialSensor/` - IMU sensor integration
- `libraries/AP_Compass/` - Magnetometer and heading sensors
- `libraries/AP_GPS/` - GPS positioning system
- `libraries/AP_RangeFinder/` - Obstacle detection sensors

## Core Sensor Classes

### Depth Sensor Integration

ArduSub uses barometric pressure sensors as depth sensors for underwater operations. The depth measurement system accounts for water pressure and provides accurate depth estimation relative to the surface.

```mermaid
graph TB
    subgraph "Depth Sensor System"
        A[Barometric Pressure Sensor] --> B[Depth Calculation Algorithm]
        B --> C[Surface Calibration]
        C --> D[Depth State Estimation]
        D --> E[Position Control Integration]
        
        F[Sensor Health Monitor] --> A
        G[Sensor Failsafe] --> F
    end
    
    subgraph "Data Flow"
        H[Raw Pressure Data] --> I[Pressure-to-Depth Conversion]
        I --> J[Kalman Filter Integration]
        J --> K[Navigation System]
    end
```

#### read_barometer()

```cpp
/**
 * @brief Read and process barometric pressure sensor for depth measurement
 * 
 * @details This method updates the barometric sensor reading and converts pressure
 *          measurements to depth relative to the water surface. The sensor requires
 *          calibration when positive altitude readings are detected, indicating
 *          the sensor needs surface reference calibration.
 * 
 * @note Called at main loop frequency (50-400Hz) for real-time depth control
 * @warning Sensor calibration is automatically triggered when altitude > 0
 *          which indicates the sensor needs surface reference adjustment
 * 
 * @see barometer.update() for raw sensor reading
 * @see barometer.update_calibration() for automatic calibration
 * 
 * Source: ArduSub/sensors.cpp:4-16
 */
void Sub::read_barometer()
```

**Implementation Details:**
- Automatic surface calibration when positive altitude detected
- Health monitoring for depth sensor presence detection
- Integration with sensor health flags for failsafe systems
- Continuous pressure-to-depth conversion optimized for underwater operations

**Calibration Requirements:**
- Surface calibration must be performed before diving
- Automatic calibration triggers when altitude readings > 0 meters
- Sensor health monitoring prevents dive operations with failed depth sensors

### Rangefinder System

The rangefinder subsystem provides obstacle detection and terrain following capabilities for underwater navigation. The system uses ultrasonic or laser rangefinders oriented downward (ROTATION_PITCH_270) for bottom detection and obstacle avoidance.

#### init_rangefinder()

```cpp
/**
 * @brief Initialize rangefinder subsystem for underwater obstacle detection
 * 
 * @details Configures rangefinder with downward orientation (ROTATION_PITCH_270)
 *          for bottom detection and terrain following. Sets up altitude filtering
 *          with RANGEFINDER_WPNAV_FILT_HZ cutoff frequency for smooth navigation.
 * 
 * @note Rangefinder orientation fixed to ROTATION_PITCH_270 for submarine operations
 * @warning Only enabled if rangefinder supports the required orientation
 * 
 * @see rangefinder.set_log_rfnd_bit() for logging configuration
 * @see rangefinder.init() for hardware initialization
 * 
 * Source: ArduSub/sensors.cpp:18-26
 */
void Sub::init_rangefinder()
```

#### read_rangefinder()

```cpp
/**
 * @brief Read and process rangefinder data for obstacle detection and terrain following
 * 
 * @details Processes rangefinder measurements with signal quality validation,
 *          tilt compensation, and terrain offset calculation. Provides filtered
 *          altitude data to navigation systems with health monitoring.
 * 
 * @note Signal quality must be >= g.rangefinder_signal_min for valid readings
 * @warning Tilt correction applied when RANGEFINDER_TILT_CORRECTION enabled
 * 
 * @param signal_quality_pct Signal quality percentage (0-100, -1 if unavailable)
 * @return Filtered rangefinder altitude and terrain offset data
 * 
 * @see rangefinder.update() for sensor data acquisition
 * @see wp_nav.set_rangefinder_terrain_offset_cm() for navigation integration
 * 
 * Source: ArduSub/sensors.cpp:29-78
 */
void Sub::read_rangefinder()
```

**Key Features:**
- Signal quality validation with configurable minimum threshold
- Automatic tilt compensation for attitude-dependent measurements
- Terrain offset calculation for precise navigation
- Integration with waypoint navigation and circle navigation systems
- Health monitoring with timeout detection (RANGEFINDER_TIMEOUT_MS)

#### rangefinder_alt_ok()

```cpp
/**
 * @brief Check if rangefinder altitude data is valid and current
 * 
 * @details Validates rangefinder status based on sensor enablement, health status,
 *          and data freshness within timeout period.
 * 
 * @return true if rangefinder data is valid and recent
 * @return false if rangefinder disabled, unhealthy, or data timeout exceeded
 * 
 * @warning Data considered invalid after RANGEFINDER_TIMEOUT_MS milliseconds
 * 
 * Source: ArduSub/sensors.cpp:81-85
 */
bool Sub::rangefinder_alt_ok() const
```

### Inertial Navigation System

The inertial navigation system integrates accelerometer and gyroscope data to provide attitude, position, and velocity estimates for underwater control systems.

#### read_inertia()

```cpp
/**
 * @brief Update inertial navigation estimates from accelerometer and AHRS data
 * 
 * @details Processes inertial sensor data to update position and velocity estimates.
 *          Retrieves position from AHRS system and updates current location with
 *          altitude referenced to water surface. Calculates climb rate for depth control.
 * 
 * @note Altitude is always absolute frame, referenced from water surface
 * @warning Returns early if vertical position status unavailable from AHRS
 * 
 * @see inertial_nav.update() for position estimate updates
 * @see pos_control.update_estimates() for control system integration
 * @see ahrs.get_location() for position data retrieval
 * 
 * Source: ArduSub/inertia.cpp:4-26
 */
void Sub::read_inertia()
```

**Navigation Data Flow:**
- Inertial navigation system provides continuous position updates
- Position control system receives updated estimates for stability
- AHRS system provides fused attitude and position data
- Altitude reference maintained relative to water surface
- Climb rate calculation supports depth control algorithms

### Sensor Health Monitoring

ArduSub implements comprehensive sensor health monitoring to ensure safe underwater operations and provide early warning of sensor failures.

#### Sensor Health Structure

```cpp
/**
 * @brief Sensor health status tracking for logging and failsafe systems
 * 
 * @details Maintains health status flags for critical sensors used in underwater
 *          operations. Health status integrated with failsafe systems for
 *          automatic response to sensor failures.
 * 
 * @member depth True if depth sensor is healthy and providing valid data
 * @member compass True if compass sensor is healthy and calibrated
 * 
 * @warning Sensor health failures trigger failsafe responses
 * @note Health status logged for post-dive analysis and maintenance
 * 
 * Source: ArduSub/Sub.h:267-270
 */
struct {
    uint8_t depth       : 1;    // true if depth sensor is healthy
    uint8_t compass     : 1;    // true if compass is healthy
} sensor_health;
```

#### Depth Sensor Index Management

```cpp
/**
 * @brief Barometric sensor instance index for external water pressure sensor
 * 
 * @details Identifies the specific barometer instance used for depth measurement
 *          in multi-sensor configurations. Essential for proper depth sensor
 *          selection and health monitoring.
 * 
 * @note Index used to select correct sensor from multiple barometer instances
 * @warning Incorrect index selection can cause depth measurement failures
 * 
 * Source: ArduSub/Sub.h:273
 */
uint8_t depth_sensor_idx;
```

## Underwater-Specific Sensor Considerations

### Depth Sensor Calibration

ArduSub's depth measurement system requires specific calibration procedures for accurate underwater operation:

```cpp
// Automatic surface calibration when positive altitude detected
if(barometer.get_altitude() > 0) {
    barometer.update_calibration();
}
```

**Calibration Requirements:**
- Surface calibration mandatory before dive operations
- Automatic recalibration when surface conditions detected
- Calibration accounts for atmospheric pressure variations
- Water density compensation for accurate depth measurement

### GPS Limitations Underwater

GPS signals cannot penetrate water effectively, limiting positioning capabilities during submerged operations:

```cpp
/**
 * @warning GPS positioning unavailable when submerged
 * @note Surface operations required for GPS position updates
 * @see Surface mode for GPS position acquisition
 */
```

**GPS Integration Strategy:**
- GPS updates only available during surface operations
- Last known GPS position maintained during dive
- Surface mode enables GPS position refresh
- Dead reckoning navigation between GPS updates

### Magnetic Declination Challenges

Underwater magnetic environments present unique challenges for compass operation:

```cpp
/**
 * @warning Underwater magnetic interference may affect compass accuracy
 * @note Iron-rich environments can cause significant compass deviation
 * @see Compass calibration procedures for underwater operations
 */
```

**Compass Considerations:**
- Metal hull interference requires careful compass placement
- Underwater magnetic anomalies affect heading accuracy
- Regular compass calibration required for precise navigation
- Backup heading estimation through GPS track when surfaced

## Sensor Fusion Architecture

```mermaid
graph TB
    subgraph "Sensor Input Layer"
        A[IMU Sensors<br/>Accelerometer/Gyroscope]
        B[Barometer<br/>Depth Measurement]
        C[Compass<br/>Magnetic Heading]
        D[GPS<br/>Surface Position]
        E[Rangefinder<br/>Obstacle Detection]
        F[Leak Detector<br/>Safety Monitoring]
    end
    
    subgraph "Sensor Processing Layer"
        G[AHRS System<br/>Attitude/Heading Reference]
        H[EKF Filter<br/>Position/Velocity Estimation]
        I[Sensor Health Monitor<br/>Fault Detection]
    end
    
    subgraph "Navigation Integration"
        J[Inertial Navigation<br/>Position Control]
        K[Waypoint Navigation<br/>Mission Execution]
        L[Failsafe System<br/>Emergency Response]
    end
    
    A --> G
    B --> H
    C --> G
    D --> H
    E --> J
    F --> I
    
    G --> J
    H --> J
    I --> L
    
    J --> K
```

### Extended Kalman Filter Integration

The EKF system fuses multiple sensor inputs for robust state estimation:

```cpp
/**
 * @brief Underwater-specific EKF configuration for sensor fusion
 * 
 * @details EKF parameters optimized for underwater operations with
 *          limited GPS availability and depth-based navigation
 * 
 * @note GPS updates only during surface operations
 * @warning Increased reliance on inertial navigation during dive
 */
```

## Safety-Critical Sensor Operations

### Leak Detection Integration

```cpp
/**
 * @brief Leak detector sensor integration for submarine safety
 * 
 * @details Monitors water ingress sensors and triggers emergency responses
 *          when leaks detected. Critical safety system for underwater operations.
 * 
 * @warning Leak detection triggers immediate failsafe response
 * @note Multiple leak sensors supported for redundancy
 * 
 * @see AP_LeakDetector library for implementation details
 * @see failsafe_leak_check() for emergency response procedures
 */
```

### Pressure Monitoring

```cpp
/**
 * @brief Internal pressure monitoring for hull integrity
 * 
 * @details Monitors internal pressure sensors to detect hull breaches
 *          or ventilation system failures during underwater operations.
 * 
 * @warning Pressure threshold violations trigger emergency surface
 * @note Pressure monitoring complements leak detection systems
 * 
 * @see failsafe_internal_pressure_check() for monitoring implementation
 */
```

### Temperature Monitoring

```cpp
/**
 * @brief Internal temperature monitoring for equipment protection
 * 
 * @details Monitors internal temperature sensors to prevent equipment
 *          overheating and ensure safe operating conditions underwater.
 * 
 * @warning Temperature threshold violations trigger protective actions
 * @note Temperature monitoring prevents equipment damage during extended dives
 * 
 * @see failsafe_internal_temperature_check() for monitoring implementation
 */
```

## Sensor Configuration Examples

### Basic Depth Sensor Setup

```cpp
/**
 * @brief Example depth sensor configuration for submarine operations
 * 
 * @code
 * // Configure barometer as depth sensor
 * barometer.set_type(0, AP_Baro::BARO_TYPE_WATER);
 * barometer.set_primary(depth_sensor_idx);
 * 
 * // Enable depth sensor health monitoring
 * ap.depth_sensor_present = barometer.healthy(depth_sensor_idx);
 * @endcode
 */
```

### Rangefinder Configuration

```cpp
/**
 * @brief Example rangefinder setup for obstacle detection
 * 
 * @code
 * // Initialize rangefinder with downward orientation
 * rangefinder.init(ROTATION_PITCH_270);
 * rangefinder.set_log_rfnd_bit(MASK_LOG_CTUN);
 * 
 * // Configure altitude filter for smooth navigation
 * rangefinder_state.alt_filt.set_cutoff_frequency(RANGEFINDER_WPNAV_FILT_HZ);
 * rangefinder_state.enabled = rangefinder.has_orientation(ROTATION_PITCH_270);
 * @endcode
 */
```

### Multi-Sensor Health Monitoring

```cpp
/**
 * @brief Example sensor health monitoring implementation
 * 
 * @code
 * // Update sensor health status
 * sensor_health.depth = barometer.healthy(depth_sensor_idx) && ap.depth_sensor_present;
 * sensor_health.compass = compass.healthy() && compass.calibrated();
 * 
 * // Check for sensor health failsafe conditions
 * if (!sensor_health.depth && control_mode == Mode::Number::ALT_HOLD) {
 *     set_mode(Mode::Number::MANUAL, ModeReason::SENSOR_FAILSAFE);
 * }
 * @endcode
 */
```

## Sensor Calibration Procedures

### Depth Sensor Calibration

```cpp
/**
 * @brief Depth sensor calibration procedure for accurate underwater measurements
 * 
 * @details Calibration must be performed at water surface before dive operations
 *          to establish proper pressure reference for depth calculations.
 * 
 * @procedure
 * 1. Position submarine at water surface
 * 2. Ensure stable surface conditions (minimal waves)
 * 3. Allow sensor stabilization period (30-60 seconds)
 * 4. Trigger automatic calibration or manual calibration command
 * 5. Verify calibration success through depth reading validation
 * 
 * @warning Improper calibration results in inaccurate depth measurements
 * @note Calibration accounts for atmospheric pressure and water density
 */
```

### Compass Calibration Underwater

```cpp
/**
 * @brief Compass calibration procedure for underwater operations
 * 
 * @details Underwater compass calibration requires special procedures due to
 *          magnetic interference from water and metal hull components.
 * 
 * @procedure
 * 1. Perform initial calibration in open air environment
 * 2. Conduct in-water calibration to account for hull effects
 * 3. Execute figure-8 patterns for comprehensive calibration
 * 4. Validate calibration through heading accuracy testing
 * 5. Record calibration parameters for consistent operation
 * 
 * @warning Metal hull interference requires careful compass placement
 * @note Regular recalibration recommended for extended operations
 */
```

## Sensor Error Handling

### Sensor Timeout Management

```cpp
/**
 * @brief Sensor timeout handling for reliable underwater operations
 * 
 * @details Implements timeout detection and recovery for all critical sensors
 *          to ensure continued operation despite intermittent sensor failures.
 * 
 * @param sensor_type Sensor type identifier for specific timeout handling
 * @param timeout_ms Maximum allowable time between valid sensor readings
 * 
 * @return true if sensor data within timeout period
 * @return false if sensor timeout detected
 * 
 * @warning Sensor timeouts may trigger failsafe responses
 * @note Timeout values optimized for underwater sensor characteristics
 */
```

### Sensor Failover Systems

```cpp
/**
 * @brief Automatic sensor failover for critical measurement systems
 * 
 * @details Provides seamless transition between primary and backup sensors
 *          when sensor failures detected during underwater operations.
 * 
 * @note Depth sensors support automatic failover between multiple barometers
 * @warning Compass failover requires careful magnetic interference consideration
 * 
 * @see sensor_health structure for health status monitoring
 * @see failsafe_sensors_check() for failover trigger conditions
 */
```

## Performance Characteristics

### Sensor Update Rates

| Sensor Type | Update Rate | Latency | Critical for |
|-------------|-------------|---------|--------------|
| **IMU (Accelerometer/Gyroscope)** | 400-8000Hz | <1ms | Attitude control |
| **Barometer (Depth)** | 25-100Hz | <10ms | Depth control |
| **Compass (Magnetometer)** | 75Hz | <15ms | Heading control |
| **GPS** | 5-10Hz | <100ms | Surface navigation |
| **Rangefinder** | 20-50Hz | <20ms | Obstacle avoidance |
| **Leak Detector** | 10Hz | <50ms | Safety monitoring |

### Sensor Accuracy Specifications

| Sensor | Accuracy | Resolution | Range |
|--------|----------|------------|-------|
| **Depth (Barometer)** | ±10cm | 1cm | 0-200m depth |
| **Attitude (IMU)** | ±0.1° | 0.01° | Full 360° |
| **Heading (Compass)** | ±2° | 0.1° | 0-360° |
| **Position (GPS)** | ±3m (±0.1m RTK) | 0.1m | Global coverage |
| **Range (Sonar)** | ±5cm | 1cm | 0.2-40m range |

## Integration with Control Systems

### Depth Control Integration

```cpp
/**
 * @brief Depth sensor integration with altitude control systems
 * 
 * @details Depth measurements feed directly into altitude control loops
 *          for precise depth maintenance during underwater operations.
 * 
 * @see AC_PosControl for position control integration
 * @see Mode::AltHold for depth hold implementation
 * @see inertial_nav for position estimation integration
 */
```

### Navigation System Integration

```cpp
/**
 * @brief Sensor data integration with navigation systems
 * 
 * @details All sensor data flows through navigation systems for
 *          waypoint following, position hold, and mission execution.
 * 
 * @see AC_WPNav for waypoint navigation integration
 * @see AC_Loiter for position hold integration
 * @see wp_nav.set_rangefinder_terrain_offset_cm() for terrain following
 */
```

## See Also

- [ArduSub Core API Reference](core.md) - Core vehicle systems and initialization
- [ArduSub Safety Systems](safety.md) - Failsafe mechanisms and emergency procedures
- [ArduSub Control Systems](control.md) - Attitude and position control integration
- [ArduSub Navigation API](navigation.md) - Waypoint navigation and mission planning

## References

- **ArduPilot AP_Baro Library**: Barometric pressure sensor drivers and calibration
- **ArduPilot AP_InertialSensor Library**: IMU sensor integration and processing
- **ArduPilot AP_Compass Library**: Magnetometer drivers and compass calibration
- **ArduPilot AP_GPS Library**: GPS receiver integration and positioning
- **ArduPilot AP_RangeFinder Library**: Ultrasonic and laser rangefinder support
- **ArduPilot AP_LeakDetector Library**: Water ingress detection and monitoring
- **ArduPilot AHRS System**: Attitude and Heading Reference System integration
- **ArduPilot EKF Implementation**: Extended Kalman Filter sensor fusion

---

*This documentation covers ArduSub's comprehensive sensor integration API for underwater vehicle operations. All methods and classes are documented with Doxygen-style comments including safety warnings, parameter descriptions, and implementation details specific to submarine environments.*