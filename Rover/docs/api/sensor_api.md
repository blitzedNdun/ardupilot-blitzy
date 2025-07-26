# Rover Sensor Integration API Documentation

## Overview

The ArduPilot Rover sensor integration framework provides comprehensive APIs for interfacing with navigation sensors, environmental monitoring systems, and proprioceptive sensors essential for autonomous ground vehicle operation. This documentation covers the complete sensor ecosystem including IMU systems, GPS receivers, compass modules, rangefinders, wheel encoders, and environmental sensors.

The sensor framework is built on the Hardware Abstraction Layer (HAL) principles, enabling consistent sensor integration across diverse hardware platforms while maintaining real-time deterministic performance requirements critical for autonomous navigation.

## Architecture

### Sensor Integration Hierarchy

```mermaid
graph TB
    subgraph "Rover Vehicle Layer"
        RV[Rover Class<br/>Main Integration Point]
    end
    
    subgraph "Sensor Management Layer"
        AHRS[AHRS System<br/>Attitude & Heading Reference]
        EKF[Extended Kalman Filter<br/>State Estimation]
        SM[Sensor Manager<br/>Health Monitoring]
    end
    
    subgraph "Sensor Driver Layer"
        IMU[AP_InertialSensor<br/>IMU Driver]
        GPS[AP_GPS<br/>GPS Driver]
        COMP[AP_Compass<br/>Compass Driver]
        RF[AP_RangeFinder<br/>Range Finder Driver]
        WE[AP_WheelEncoder<br/>Wheel Encoder Driver]
        BAT[AP_BattMonitor<br/>Battery Monitor]
        OPT[AP_OpticalFlow<br/>Optical Flow Driver]
    end
    
    subgraph "Hardware Abstraction Layer"
        HAL[AP_HAL<br/>Platform Abstraction]
        I2C[I2C Interface]
        SPI[SPI Interface]
        UART[UART Interface]
        GPIO[GPIO Interface]
    end
    
    RV --> AHRS
    RV --> EKF
    RV --> SM
    
    AHRS --> IMU
    AHRS --> GPS
    AHRS --> COMP
    EKF --> IMU
    EKF --> GPS
    EKF --> RF
    EKF --> WE
    SM --> BAT
    SM --> OPT
    
    IMU --> HAL
    GPS --> HAL
    COMP --> HAL
    RF --> HAL
    WE --> HAL
    BAT --> HAL
    OPT --> HAL
    
    HAL --> I2C
    HAL --> SPI
    HAL --> UART
    HAL --> GPIO
```

### Core Sensor Interfaces

| Sensor System | Primary Interface | Update Rate | Critical for Navigation |
|---------------|------------------|-------------|------------------------|
| **IMU (Gyro/Accel)** | AP_InertialSensor | 400-8000Hz | Critical - Attitude control |
| **GPS Receiver** | AP_GPS | 5-20Hz | Critical - Position estimation |
| **Compass/Magnetometer** | AP_Compass | 10-100Hz | High - Heading reference |
| **Range Finder** | AP_RangeFinder | 20-50Hz | Medium - Obstacle detection |
| **Wheel Encoder** | AP_WheelEncoder | 50Hz | High - Dead reckoning |
| **Battery Monitor** | AP_BattMonitor | 10Hz | Critical - Power management |
| **Optical Flow** | AP_OpticalFlow | 20Hz | Medium - Visual odometry |

## IMU Integration API

### Overview

The Inertial Measurement Unit (IMU) integration provides high-rate gyroscope and accelerometer data essential for vehicle attitude control and state estimation. The Rover system supports multiple IMU instances for redundancy and enhanced accuracy.

### Interface Definition

```cpp
/**
 * @brief IMU sensor integration through AHRS system
 * 
 * @details The IMU integration is managed through the AHRS (Attitude and Heading
 *          Reference System) which provides attitude estimation, gyro bias correction,
 *          and accelerometer calibration. Multiple IMU instances are supported for
 *          redundancy and sensor fusion.
 * 
 * Source: Rover/Rover.h:287 - ahrs_update() function
 * Source: libraries/AP_InertialSensor/ - IMU driver implementation
 */
class IMU_Integration {
public:
    /**
     * @brief Update AHRS system with IMU data
     * 
     * @details Called at main loop rate (typically 50Hz) to update attitude
     *          estimation using gyroscope and accelerometer measurements.
     *          Integrates with EKF for state estimation and motor control.
     * 
     * @note This function must be called at consistent intervals for proper
     *       attitude estimation and control loop stability
     * @warning Irregular update timing can cause attitude drift and instability
     */
    void ahrs_update();
    
    /**
     * @brief Initialize IMU calibration and configuration
     * 
     * @details Performs IMU initialization including bias estimation, scale factor
     *          calibration, and sensor health verification. Must be called during
     *          vehicle startup before arming is allowed.
     * 
     * Source: Rover/Rover.h:398 - startup_INS() function
     */
    void startup_INS();
};
```

### IMU Configuration Parameters

| Parameter | Default | Range | Description | Safety Impact |
|-----------|---------|-------|-------------|---------------|
| **INS_GYRO_FILTER** | 20Hz | 0-100Hz | Gyroscope low-pass filter frequency | High - Affects control stability |
| **INS_ACCEL_FILTER** | 20Hz | 0-100Hz | Accelerometer low-pass filter frequency | Medium - Affects navigation accuracy |
| **INS_USE** | 1 | 0-3 | Primary IMU selection (0=first, 1=second, etc.) | Critical - Sensor selection |
| **INS_ENABLE_MASK** | 3 | 1-255 | Bitmask of enabled IMU instances | High - Redundancy configuration |

### IMU Health Monitoring

```cpp
/**
 * @brief IMU health monitoring and diagnostics
 * 
 * @details Monitors IMU sensor health including bias stability, noise levels,
 *          temperature effects, and consistency between multiple IMU instances.
 *          Provides health flags and error reporting for pre-arm checks.
 */
struct IMU_Health {
    bool gyro_healthy;           ///< Gyroscope health status
    bool accel_healthy;          ///< Accelerometer health status
    float gyro_bias_norm;        ///< Gyroscope bias magnitude (rad/s)
    float accel_bias_norm;       ///< Accelerometer bias magnitude (m/s²)
    uint32_t last_update_ms;     ///< Time of last IMU update (milliseconds)
    uint8_t error_count;         ///< Cumulative error counter
    
    /**
     * @brief Check if IMU is healthy for navigation
     * @return true if IMU passes all health checks
     */
    bool is_healthy() const {
        return gyro_healthy && accel_healthy && 
               (AP_HAL::millis() - last_update_ms < 100);
    }
};
```

### Performance Specifications

| Specification | Typical Value | Requirements | Notes |
|---------------|---------------|--------------|-------|
| **Update Rate** | 400-1000Hz | Min 100Hz | Higher rates improve control performance |
| **Gyro Bias Stability** | <0.1°/hr | <1.0°/hr | Critical for attitude accuracy |
| **Accel Bias Stability** | <0.1mg | <1.0mg | Important for velocity estimation |
| **Noise Density** | <0.01°/√Hz | <0.1°/√Hz | Affects filter performance |
| **Temperature Drift** | <0.01°/°C | <0.1°/°C | Compensated in software |

## GPS Integration API

### Overview

GPS integration provides global position and velocity information essential for waypoint navigation, return-to-launch functionality, and position hold modes. The system supports multiple GPS receivers for redundancy and enhanced accuracy including RTK (Real-Time Kinematic) systems for centimeter-level precision.

### Interface Definition

```cpp
/**
 * @brief GPS receiver integration and management
 * 
 * @details GPS integration handles multiple receiver types including standard
 *          L1 GPS, dual-frequency receivers, and RTK systems. Provides position,
 *          velocity, and timing information for navigation and control systems.
 * 
 * Source: libraries/AP_GPS/ - GPS driver implementation
 */
class GPS_Integration {
public:
    /**
     * @brief GPS status and quality indicators
     */
    enum GPS_Status {
        NO_GPS = 0,         ///< No GPS detected
        NO_FIX = 1,         ///< GPS detected but no position fix
        GPS_OK_FIX_2D = 2,  ///< 2D position fix available
        GPS_OK_FIX_3D = 3,  ///< 3D position fix available
        GPS_OK_FIX_DGPS = 4,///< Differential GPS fix
        GPS_OK_FIX_RTK_FLOAT = 5, ///< RTK float solution
        GPS_OK_FIX_RTK_FIXED = 6  ///< RTK fixed solution (cm accuracy)
    };
    
    /**
     * @brief Get current GPS position and status
     * 
     * @param[out] location Current GPS location (lat/lon/alt)
     * @param[out] status GPS fix status and quality
     * @param[out] hdop Horizontal dilution of precision
     * @param[out] num_sats Number of satellites in use
     * @return true if GPS data is valid and recent
     * 
     * @note Position accuracy depends on fix type and atmospheric conditions
     * @warning Always check status and HDOP before using position data
     */
    bool get_position(Location& location, GPS_Status& status, 
                     float& hdop, uint8_t& num_sats);
    
    /**
     * @brief Get GPS velocity information
     * 
     * @param[out] velocity_ned North-East-Down velocity vector (m/s)
     * @param[out] ground_speed 2D ground speed (m/s)
     * @param[out] ground_course Ground track angle (degrees)
     * @return true if velocity data is valid
     */
    bool get_velocity(Vector3f& velocity_ned, float& ground_speed, 
                     float& ground_course);
};
```

### GPS Configuration Parameters

| Parameter | Default | Range | Description | Accuracy Impact |
|-----------|---------|-------|-------------|-----------------|
| **GPS_TYPE** | 1 | 0-22 | GPS receiver type (Auto/uBlox/etc.) | High - Protocol compatibility |
| **GPS_MIN_ELEV** | -100° | -90° to 90° | Minimum satellite elevation angle | Medium - Signal quality |
| **GPS_GNSS_MODE** | 0 | 0-7 | GNSS constellation selection | High - Satellite availability |
| **GPS_AUTO_SWITCH** | 1 | 0-2 | Automatic GPS switching policy | Critical - Redundancy behavior |

### RTK Integration

```cpp
/**
 * @brief Real-Time Kinematic GPS integration
 * 
 * @details RTK GPS provides centimeter-level positioning accuracy using
 *          differential corrections from a base station or NTRIP service.
 *          Requires dual-frequency GPS receivers and correction data stream.
 */
class RTK_Integration {
public:
    /**
     * @brief RTK correction data injection
     * 
     * @param correction_data RTCM3 correction message buffer
     * @param length Length of correction data in bytes
     * @return true if correction data was successfully processed
     * 
     * @note Correction data must be fresh (typically <30 seconds old)
     * @warning Invalid correction data can degrade position accuracy
     */
    bool inject_correction_data(const uint8_t* correction_data, uint16_t length);
    
    /**
     * @brief Get RTK status and accuracy estimates
     * 
     * @param[out] rtk_status Current RTK solution status
     * @param[out] accuracy_estimate Position accuracy estimate (meters)
     * @param[out] baseline_distance Distance to RTK base station (meters)
     * @return true if RTK system is operational
     */
    bool get_rtk_status(GPS_Status& rtk_status, float& accuracy_estimate, 
                       float& baseline_distance);
};
```

### GPS Performance Specifications

| Specification | Standard GPS | DGPS | RTK Float | RTK Fixed |
|---------------|--------------|------|-----------|-----------|
| **Horizontal Accuracy** | 2-5m | 1-2m | 0.3-1m | 1-5cm |
| **Vertical Accuracy** | 3-8m | 2-3m | 0.5-1.5m | 2-10cm |
| **Update Rate** | 5-10Hz | 5-10Hz | 5-20Hz | 5-20Hz |
| **Time to Fix** | 30-60s | 30-60s | 10-30s | 30-180s |
| **Baseline Limit** | N/A | N/A | 20km | 15km |

## Compass Integration API

### Overview

Compass (magnetometer) integration provides magnetic heading reference essential for navigation and orientation control. The system supports multiple compass instances with automatic calibration, interference detection, and magnetic declination correction.

### Interface Definition

```cpp
/**
 * @brief Compass/magnetometer integration and management
 * 
 * @details Compass integration provides magnetic heading reference with support
 *          for multiple magnetometer instances, automatic calibration, and
 *          interference detection. Critical for heading control and navigation.
 * 
 * Source: Rover/sensors.cpp:6 - update_compass() function
 */
class Compass_Integration {
public:
    /**
     * @brief Update compass readings and heading calculation
     * 
     * @details Called at 10Hz to read magnetometer data and update heading
     *          reference. Integrates with AHRS for attitude-compensated heading
     *          and applies magnetic declination corrections.
     * 
     * Source: Rover/sensors.cpp:8 - compass.read() call
     * 
     * @note Regular updates are essential for heading accuracy and drift correction
     * @warning Magnetic interference can significantly affect heading accuracy
     */
    void update_compass();
    
    /**
     * @brief Perform compass calibration procedure
     * 
     * @param calibration_type Type of calibration (simple, comprehensive, etc.)
     * @return true if calibration completed successfully
     * 
     * @details Compass calibration compensates for hard and soft iron effects
     *          caused by vehicle's magnetic field and nearby ferrous materials.
     *          Should be performed in magnetically clean environment.
     * 
     * @warning Improper calibration can cause significant heading errors
     */
    bool calibrate_compass(uint8_t calibration_type);
    
    /**
     * @brief Get compass health and interference status
     * 
     * @param[out] heading_deg Current magnetic heading (degrees)
     * @param[out] health_status Compass health indicator
     * @param[out] interference_level Magnetic interference level (0-100%)
     * @return true if compass data is valid and healthy
     */
    bool get_compass_status(float& heading_deg, bool& health_status, 
                           uint8_t& interference_level);
};
```

### Compass Configuration Parameters

| Parameter | Default | Range | Description | Navigation Impact |
|-----------|---------|-------|-------------|-------------------|
| **COMPASS_USE** | 1 | 0-1 | Enable compass for navigation | Critical - Heading reference |
| **COMPASS_AUTODEC** | 1 | 0-1 | Automatic magnetic declination | High - True vs magnetic north |
| **COMPASS_DEC** | 0° | ±180° | Manual magnetic declination | High - Local magnetic variation |
| **COMPASS_EXTERNAL** | 0 | 0-3 | External compass selection | Medium - Interference reduction |

### Calibration Procedures

```cpp
/**
 * @brief Compass calibration state machine and procedures
 * 
 * @details Implements multiple calibration methods including simple offset
 *          calibration and comprehensive ellipsoid fitting for hard/soft
 *          iron compensation.
 */
class Compass_Calibration {
public:
    /**
     * @brief Calibration quality assessment
     */
    struct CalibrationQuality {
        float fitness;           ///< Calibration fitness score (0.0-1.0)
        uint16_t sample_count;   ///< Number of calibration samples
        float offsets_norm;      ///< Magnitude of offset corrections
        bool sufficient_data;    ///< True if enough data for reliable calibration
    };
    
    /**
     * @brief Start compass calibration procedure
     * 
     * @param auto_rotation True to use vehicle motion for calibration
     * @return true if calibration started successfully
     * 
     * @note Vehicle should be rotated through all orientations during calibration
     * @warning Keep vehicle away from magnetic interference during calibration
     */
    bool start_calibration(bool auto_rotation = false);
    
    /**
     * @brief Get calibration progress and quality
     * 
     * @param[out] progress Calibration progress percentage (0-100%)
     * @param[out] quality Calibration quality metrics
     * @return true if calibration is active
     */
    bool get_calibration_status(uint8_t& progress, CalibrationQuality& quality);
};
```

### Magnetic Interference Detection

| Interference Source | Typical Impact | Detection Method | Mitigation Strategy |
|-------------------|----------------|------------------|-------------------|
| **Vehicle Electronics** | 5-15° error | Baseline deviation | External compass mounting |
| **Metal Structures** | 10-30° error | Calibration fitness | Careful sensor placement |
| **Power Systems** | 20-45° error | Current correlation | Shielding and filtering |
| **Environmental** | 2-10° error | Consistency checking | Multi-compass validation |

## Range Finder Integration API

### Overview

Range finder integration provides obstacle detection and terrain following capabilities essential for autonomous navigation safety. The system supports multiple range finder types including ultrasonic, laser, and radar sensors with configurable mounting orientations.

### Interface Definition

```cpp
/**
 * @brief Range finder sensor integration and management
 * 
 * @details Range finder integration supports multiple sensor types and mounting
 *          orientations for obstacle detection, terrain following, and precision
 *          landing applications.
 * 
 * Source: Rover/sensors.cpp:83 - read_rangefinders() function
 * Source: Rover/Rover.h:209-212 - rangefinder timing tracking
 */
class RangeFinder_Integration {
public:
    /**
     * @brief Update range finder measurements
     * 
     * @details Called at scheduler rate to update all range finder instances.
     *          Provides distance measurements for obstacle avoidance and terrain
     *          following. Integrates with logging system for analysis.
     * 
     * Source: Rover/sensors.cpp:85 - rangefinder.update() call
     * 
     * @note Update rate depends on sensor type and configuration
     * @warning Sensor readings may be affected by environmental conditions
     */
    void read_rangefinders();
    
    /**
     * @brief Get range measurements for all configured sensors
     * 
     * @param[out] distances Array of distance measurements (meters)
     * @param[out] orientations Array of sensor orientations
     * @param max_sensors Maximum number of sensors to report
     * @return Number of valid range measurements
     * 
     * @note Distance accuracy varies by sensor type and environmental conditions
     * @warning Out-of-range readings may return maximum sensor range
     */
    uint8_t get_range_measurements(float distances[], uint8_t orientations[], 
                                  uint8_t max_sensors);
    
    /**
     * @brief Get range finder health and status
     * 
     * @param sensor_id Range finder instance ID (0-based)
     * @param[out] status Sensor status (healthy/unhealthy/out_of_range)
     * @param[out] last_update_ms Time of last valid measurement
     * @return true if sensor exists and is configured
     */
    bool get_rangefinder_status(uint8_t sensor_id, uint8_t& status, 
                              uint32_t& last_update_ms);
};
```

### Range Finder Configuration

| Parameter | Default | Range | Description | Application |
|-----------|---------|-------|-------------|-------------|
| **RNGFND_TYPE** | 0 | 0-25 | Range finder sensor type | Hardware selection |
| **RNGFND_PIN** | -1 | -1-15 | Analog pin for analog sensors | Hardware connection |
| **RNGFND_SCALING** | 3.0 | 0.001-12.7 | Scaling factor for analog sensors | Calibration |
| **RNGFND_OFFSET** | 0.0 | 0-32.766 | Distance offset correction (m) | Mounting compensation |
| **RNGFND_ORIENT** | 25 | 0-45 | Sensor orientation/mounting angle | Directional sensing |
| **RNGFND_MIN_CM** | 20 | 5-1000 | Minimum reliable distance (cm) | Dead zone elimination |
| **RNGFND_MAX_CM** | 700 | 30-8000 | Maximum reliable distance (cm) | Range limitation |

### Sensor Type Support

```cpp
/**
 * @brief Supported range finder sensor types
 * 
 * @details ArduPilot supports a wide variety of range finder sensors with
 *          different interfaces and capabilities. Each type requires specific
 *          configuration and may have unique performance characteristics.
 */
enum RangeFinder_Type {
    RANGEFINDER_TYPE_NONE = 0,        ///< Disabled
    RANGEFINDER_TYPE_ANALOG = 1,      ///< Analog voltage sensor
    RANGEFINDER_TYPE_MAXBOTIX_I2C = 2,///< MaxBotix I2C ultrasonic
    RANGEFINDER_TYPE_LIDARLITE_V2 = 5,///< PulsedLight LiDAR-Lite v2
    RANGEFINDER_TYPE_LIDARLITE_V3 = 6,///< PulsedLight LiDAR-Lite v3
    RANGEFINDER_TYPE_LIGHTWARE_SERIAL = 8, ///< Lightware SF series
    RANGEFINDER_TYPE_BENEWAKE_TFmini = 20,  ///< Benewake TFmini LiDAR
    RANGEFINDER_TYPE_BENEWAKE_TF02 = 21,    ///< Benewake TF02 LiDAR
    RANGEFINDER_TYPE_BENEWAKE_TF03 = 22,    ///< Benewake TF03 LiDAR
    RANGEFINDER_TYPE_VL53L0X = 16,          ///< ST VL53L0X Time-of-Flight
    RANGEFINDER_TYPE_VL53L1X = 17           ///< ST VL53L1X Time-of-Flight
};
```

### Performance Specifications by Sensor Type

| Sensor Type | Range | Accuracy | Update Rate | Environment Limitations |
|-------------|-------|----------|-------------|------------------------|
| **Ultrasonic (MaxBotix)** | 0.2-7m | ±1% | 10Hz | Affected by wind, temperature |
| **LiDAR-Lite v3** | 0.05-40m | ±2.5cm | 500Hz | Affected by reflectivity |
| **Lightware SF11/C** | 0.1-120m | ±10cm | 50Hz | Eye-safe laser |
| **TFmini LiDAR** | 0.3-12m | ±6cm | 100Hz | Indoor/outdoor capable |
| **VL53L0X ToF** | 0.03-2m | ±3% | 50Hz | Ambient light sensitive |

## Wheel Encoder Integration API

### Overview

Wheel encoder integration provides proprioceptive odometry for dead reckoning navigation when GPS is unavailable. The system supports multiple encoder types and provides high-accuracy distance and speed measurements for enhanced navigation performance.

### Interface Definition

```cpp
/**
 * @brief Wheel encoder integration and odometry processing
 * 
 * @details Wheel encoder integration provides accurate distance and speed
 *          measurements for dead reckoning navigation. Supports multiple
 *          encoder types and integrates with EKF for enhanced state estimation.
 * 
 * Source: Rover/sensors.cpp:12 - update_wheel_encoder() function
 * Source: Rover/Rover.h:233-238 - wheel encoder state tracking
 */
class WheelEncoder_Integration {
public:
    /**
     * @brief Update wheel encoder measurements and send to EKF
     * 
     * @details Called at 50Hz to read encoder data and provide odometry
     *          information to the Extended Kalman Filter for position estimation.
     *          Handles multiple encoder instances with round-robin processing.
     * 
     * Source: Rover/sensors.cpp:20 - g2.wheel_encoder.update() call
     * Source: Rover/sensors.cpp:73 - ahrs.EKF3.writeWheelOdom() call
     * 
     * @note Encoder data is sent to EKF at 50Hz maximum rate per encoder
     * @warning Wheel slip conditions can affect odometry accuracy
     */
    void update_wheel_encoder();
    
    /**
     * @brief Get cumulative distance traveled by each encoder
     * 
     * @param encoder_id Encoder instance ID (0-based)
     * @return Cumulative distance in meters since system start
     * 
     * Source: Rover/Rover.h:234 - wheel_encoder_last_distance_m tracking
     * 
     * @note Distance is reset only on system restart
     * @warning Distance may accumulate errors over long periods
     */
    float get_encoder_distance(uint8_t encoder_id);
    
    /**
     * @brief Get encoder health and update status
     * 
     * @param encoder_id Encoder instance ID
     * @param[out] last_update_ms Time of last encoder reading
     * @param[out] delta_time Time between encoder readings (seconds)
     * @return true if encoder is healthy and providing data
     */
    bool get_encoder_health(uint8_t encoder_id, uint32_t& last_update_ms, 
                           float& delta_time);
};
```

### Wheel Encoder Configuration

| Parameter | Default | Range | Description | Accuracy Impact |
|-----------|---------|-------|-------------|-----------------|
| **WENC_TYPE** | 0 | 0-2 | Encoder type (None/Quadrature/Single) | Critical - Counting method |
| **WENC_CPR** | 1024 | 1-65535 | Counts per revolution | High - Resolution setting |
| **WENC_RADIUS** | 0.08 | 0.001-10.0 | Wheel radius in meters | Critical - Distance calculation |
| **WENC_POS_X/Y/Z** | 0.0 | ±10.0 | Encoder position offset (m) | Medium - Mounting location |

### EKF Integration

```cpp
/**
 * @brief Wheel encoder data integration with Extended Kalman Filter
 * 
 * @details Encoder data is processed and sent to EKF3 for fusion with other
 *          navigation sensors. Provides accurate velocity and position updates
 *          especially when GPS is degraded or unavailable.
 */
class WheelEncoder_EKF_Integration {
public:
    /**
     * @brief Send wheel odometry data to EKF
     * 
     * @param delta_angle Change in wheel angle since last update (radians)
     * @param delta_time Time interval for measurement (seconds)
     * @param timestamp_ms Time when measurement was taken
     * @param pos_offset Position offset of encoder from vehicle center
     * @param wheel_radius Wheel radius for distance calculation
     * 
     * Source: Rover/sensors.cpp:73-77 - EKF3.writeWheelOdom() call
     * 
     * @note EKF processes encoder data with configurable noise parameters
     * @warning Incorrect wheel radius significantly affects position accuracy
     */
    void send_to_ekf(float delta_angle, float delta_time, uint32_t timestamp_ms,
                    const Vector3f& pos_offset, float wheel_radius);
};
```

### Performance Characteristics

| Specification | Typical Value | Range | Impact on Navigation |
|---------------|---------------|-------|---------------------|
| **Update Rate** | 50Hz | 10-100Hz | Higher rates improve odometry accuracy |
| **Resolution** | 1024 CPR | 100-65535 | Higher resolution improves distance accuracy |
| **Distance Accuracy** | 0.1% | 0.01-1% | Depends on wheel radius calibration |
| **Slip Detection** | Not available | N/A | Wheel slip affects accuracy |

## Environmental Sensor Integration API

### Overview

Environmental sensor integration provides atmospheric and ambient condition monitoring for enhanced autonomous operation. This includes wind sensing, temperature monitoring, humidity measurement, and atmospheric pressure sensing beyond basic barometric altitude.

### Interface Definition

```cpp
/**
 * @brief Environmental sensor integration and monitoring
 * 
 * @details Environmental sensors provide atmospheric condition data for
 *          performance optimization, safety monitoring, and operational
 *          decision making. Includes wind sensors, temperature probes,
 *          humidity sensors, and atmospheric pressure monitoring.
 */
class Environmental_Integration {
public:
    /**
     * @brief Wind sensor integration and processing
     * 
     * @details Wind sensors provide wind speed and direction measurements
     *          for navigation compensation and operational safety. Critical
     *          for sailing vehicles and performance optimization.
     */
    struct WindSensor {
        float wind_speed_ms;      ///< Wind speed in m/s
        float wind_direction_deg; ///< Wind direction in degrees (0-360°)
        float apparent_wind_speed;///< Apparent wind speed (m/s) 
        float apparent_wind_dir;  ///< Apparent wind direction (degrees)
        uint32_t last_update_ms;  ///< Time of last wind measurement
        bool data_valid;          ///< Wind data validity flag
        
        /**
         * @brief Get true wind vector compensated for vehicle motion
         * 
         * @param vehicle_speed Current vehicle ground speed (m/s)
         * @param vehicle_heading Current vehicle heading (degrees)
         * @param[out] true_wind_speed Compensated wind speed (m/s)
         * @param[out] true_wind_direction Compensated wind direction (degrees)
         * @return true if compensation calculation successful
         */
        bool get_true_wind(float vehicle_speed, float vehicle_heading,
                          float& true_wind_speed, float& true_wind_direction);
    };
    
    /**
     * @brief Temperature sensor monitoring
     * 
     * @details Temperature monitoring for component health, performance
     *          compensation, and environmental condition logging.
     */
    struct TemperatureSensor {
        float ambient_temp_c;     ///< Ambient temperature (°C)
        float internal_temp_c;    ///< Internal component temperature (°C)
        float max_operating_temp; ///< Maximum safe operating temperature
        bool overheat_warning;    ///< Temperature warning flag
        
        /**
         * @brief Check temperature limits and generate warnings
         * @return true if all temperatures within safe operating range
         */
        bool check_temperature_limits();
    };
};
```

### Wind Sensor Configuration

| Parameter | Default | Range | Description | Application |
|-----------|---------|-------|-------------|-------------|
| **WIND_TYPE** | 0 | 0-5 | Wind sensor type selection | Hardware interface |
| **WIND_DIR_PIN** | -1 | -1-15 | Wind direction analog pin | Analog interface |
| **WIND_SPD_PIN** | -1 | -1-15 | Wind speed analog pin | Analog interface |
| **WIND_VANE_CAL** | 0.0 | 0-360° | Wind vane calibration offset | Direction accuracy |

### Atmospheric Pressure Beyond Barometric

```cpp
/**
 * @brief Enhanced atmospheric pressure monitoring
 * 
 * @details Beyond basic barometric altitude, atmospheric pressure monitoring
 *          provides weather trend analysis, altitude compensation, and
 *          performance optimization data.
 */
class AtmosphericPressure_Extended {
public:
    /**
     * @brief Pressure trend analysis for weather prediction
     * 
     * @param[out] pressure_trend Pressure change rate (hPa/hour)
     * @param[out] weather_tendency Weather trend indicator
     * @return true if trend data is available
     * 
     * @note Requires sustained pressure monitoring over time
     */
    bool get_pressure_trend(float& pressure_trend, uint8_t& weather_tendency);
    
    /**
     * @brief Density altitude calculation for performance
     * 
     * @param temperature_c Current temperature (°C)
     * @param humidity_percent Relative humidity (%)
     * @return Density altitude in meters
     * 
     * @note Affects vehicle performance calculations
     */
    float calculate_density_altitude(float temperature_c, float humidity_percent);
};
```

## Sensor Redundancy and Failover

### Overview

Sensor redundancy and automatic failover mechanisms ensure continued safe operation when individual sensors fail or provide degraded performance. The system implements hierarchical sensor prioritization and seamless switching between sensor instances.

### Redundancy Architecture

```cpp
/**
 * @brief Sensor redundancy and failover management
 * 
 * @details Implements multi-level sensor redundancy with automatic failover
 *          and health monitoring. Provides seamless switching between sensor
 *          instances without disrupting vehicle operation.
 */
class Sensor_Redundancy {
public:
    /**
     * @brief Sensor health monitoring and failure detection
     */
    struct SensorHealth {
        bool primary_healthy;     ///< Primary sensor health status
        bool secondary_healthy;   ///< Secondary sensor health status
        uint8_t active_sensor;    ///< Currently active sensor instance
        uint32_t failover_count;  ///< Number of automatic failovers
        float health_score;       ///< Composite health score (0.0-1.0)
        
        /**
         * @brief Evaluate sensor health and trigger failover if needed
         * @return true if failover action was taken
         */
        bool evaluate_and_failover();
    };
    
    /**
     * @brief IMU redundancy management
     * 
     * @details Manages multiple IMU instances with automatic switching
     *          based on sensor health, consistency, and performance metrics.
     */
    class IMU_Redundancy {
    public:
        /**
         * @brief Check IMU consistency between instances
         * 
         * @param[out] max_gyro_diff Maximum gyro difference between instances
         * @param[out] max_accel_diff Maximum accel difference between instances
         * @return true if all IMUs are consistent within thresholds
         * 
         * @warning Large differences indicate sensor failure or mounting issues
         */
        bool check_imu_consistency(float& max_gyro_diff, float& max_accel_diff);
        
        /**
         * @brief Force IMU failover to specific instance
         * 
         * @param instance_id Target IMU instance (0-based)
         * @return true if failover completed successfully
         * 
         * @note Manual failover bypasses automatic health checking
         */
        bool force_imu_failover(uint8_t instance_id);
    };
    
    /**
     * @brief GPS redundancy management
     */
    class GPS_Redundancy {
    public:
        /**
         * @brief Automatic GPS switching based on accuracy and health
         * 
         * @details Evaluates multiple GPS receivers and automatically
         *          switches to the most accurate and reliable instance.
         *          Considers fix type, HDOP, satellite count, and consistency.
         */
        void auto_switch_gps();
        
        /**
         * @brief GPS blending for enhanced accuracy
         * 
         * @param[out] blended_position Weighted average position
         * @param[out] blended_velocity Weighted average velocity
         * @return true if blending was successful
         * 
         * @note Blending uses multiple GPS receivers for improved accuracy
         */
        bool blend_gps_data(Location& blended_position, Vector3f& blended_velocity);
    };
};
```

### Failover Thresholds and Timing

| Sensor Type | Health Check Rate | Failover Threshold | Recovery Time |
|-------------|------------------|-------------------|---------------|
| **IMU** | 400Hz | Bias >1°/s or noise >2x nominal | <10ms |
| **GPS** | 5Hz | HDOP >4.0 or age >2s | <1s |
| **Compass** | 10Hz | Deviation >15° or interference >50% | <200ms |
| **Range Finder** | 20Hz | No reading >1s or out-of-range >10s | <100ms |

## Coordinate Frame Transformations

### Overview

Coordinate frame transformations handle the conversion between different reference frames used by sensors and the vehicle navigation system. Proper frame handling is essential for accurate sensor fusion and navigation performance.

### Reference Frame Definitions

```cpp
/**
 * @brief Coordinate frame transformation and management
 * 
 * @details Handles transformations between various coordinate frames used
 *          in sensor integration and navigation. Ensures consistent data
 *          interpretation across all sensor types and mounting orientations.
 */
class CoordinateFrame_Transform {
public:
    /**
     * @brief Standard coordinate frame definitions
     */
    enum ReferenceFrame {
        FRAME_BODY,          ///< Vehicle body frame (forward-right-down)
        FRAME_NED,           ///< North-East-Down navigation frame
        FRAME_ENU,           ///< East-North-Up navigation frame
        FRAME_SENSOR,        ///< Sensor-specific frame
        FRAME_EARTH          ///< Earth-centered Earth-fixed frame
    };
    
    /**
     * @brief Sensor mounting orientation handling
     * 
     * @details Sensors may be mounted in various orientations relative to
     *          the vehicle body frame. This structure handles the rotation
     *          matrix and translation vector for proper data transformation.
     */
    struct SensorMount {
        Matrix3f rotation_matrix;  ///< Rotation from sensor to body frame
        Vector3f translation;      ///< Translation from body origin to sensor
        uint8_t orientation_id;    ///< Standard orientation identifier
        
        /**
         * @brief Transform sensor data to body frame
         * 
         * @param sensor_data Raw sensor measurement
         * @return Sensor data transformed to body frame
         * 
         * @note Applies both rotation and translation transformations
         */
        Vector3f transform_to_body(const Vector3f& sensor_data);
        
        /**
         * @brief Get standard orientation matrix
         * 
         * @param orientation Standard orientation ID (0-45)
         * @return Rotation matrix for the specified orientation
         * 
         * @details Standard orientations cover common sensor mounting
         *          configurations including rotations and inversions.
         */
        static Matrix3f get_orientation_matrix(uint8_t orientation);
    };
    
    /**
     * @brief Body to navigation frame transformation
     * 
     * @param body_vector Vector in body frame
     * @param attitude Current vehicle attitude (roll, pitch, yaw)
     * @return Vector transformed to navigation frame
     * 
     * @note Uses current AHRS attitude estimate for transformation
     */
    Vector3f body_to_nav(const Vector3f& body_vector, const Vector3f& attitude);
    
    /**
     * @brief Navigation to body frame transformation
     * 
     * @param nav_vector Vector in navigation frame
     * @param attitude Current vehicle attitude (roll, pitch, yaw)
     * @return Vector transformed to body frame
     */
    Vector3f nav_to_body(const Vector3f& nav_vector, const Vector3f& attitude);
};
```

### Standard Sensor Orientations

| Orientation ID | Description | Roll | Pitch | Yaw | Common Use |
|---------------|-------------|------|-------|-----|------------|
| **0** | None (default) | 0° | 0° | 0° | Forward-facing sensor |
| **1** | Yaw 45° | 0° | 0° | 45° | Diagonal mounting |
| **2** | Yaw 90° | 0° | 0° | 90° | Right-facing sensor |
| **4** | Yaw 180° | 0° | 0° | 180° | Rear-facing sensor |
| **8** | Yaw 270° | 0° | 0° | 270° | Left-facing sensor |
| **12** | Pitch 180° | 0° | 180° | 0° | Upside-down mounting |
| **25** | Pitch 270° | 0° | 270° | 0° | Downward-facing sensor |

## Sensor Health Monitoring

### Overview

Comprehensive sensor health monitoring provides early detection of sensor degradation, failure prediction, and automatic compensation strategies. The system continuously evaluates sensor performance and provides diagnostic information for maintenance and troubleshooting.

### Health Monitoring Framework

```cpp
/**
 * @brief Comprehensive sensor health monitoring and diagnostics
 * 
 * @details Implements continuous health monitoring for all sensor types
 *          including performance metrics, failure prediction, and diagnostic
 *          reporting. Provides early warning of sensor degradation.
 */
class Sensor_HealthMonitor {
public:
    /**
     * @brief Health status levels
     */
    enum HealthStatus {
        HEALTH_UNKNOWN = 0,    ///< Health status not determined
        HEALTH_GOOD = 1,       ///< Sensor operating normally
        HEALTH_WARNING = 2,    ///< Degraded performance detected
        HEALTH_CRITICAL = 3,   ///< Sensor failure imminent
        HEALTH_FAILED = 4      ///< Sensor has failed
    };
    
    /**
     * @brief Comprehensive health metrics structure
     */
    struct HealthMetrics {
        HealthStatus status;         ///< Overall health status
        float performance_score;     ///< Performance score (0.0-1.0)
        uint32_t error_count;       ///< Cumulative error counter
        uint32_t last_good_ms;      ///< Time of last good reading
        float noise_level;          ///< Current noise level
        float bias_drift;           ///< Bias drift rate
        bool calibration_valid;     ///< Calibration validity flag
        
        /**
         * @brief Calculate composite health score
         * @return Overall health score combining all metrics
         */
        float calculate_health_score() const;
        
        /**
         * @brief Check if sensor requires maintenance
         * @return true if maintenance is recommended
         */
        bool needs_maintenance() const;
    };
    
    /**
     * @brief IMU-specific health monitoring
     */
    class IMU_HealthMonitor {
    public:
        /**
         * @brief Monitor IMU vibration levels
         * 
         * @param[out] vibration_level Current vibration magnitude
         * @param[out] clipping_detected True if sensor clipping detected
         * @return Health status based on vibration analysis
         * 
         * @warning High vibration can cause navigation errors
         */
        HealthStatus monitor_vibration(float& vibration_level, 
                                     bool& clipping_detected);
        
        /**
         * @brief Monitor IMU temperature effects
         * 
         * @param[out] temp_compensation Temperature compensation applied
         * @param[out] temp_drift Temperature-induced drift
         * @return Health status based on temperature analysis
         */
        HealthStatus monitor_temperature(float& temp_compensation, 
                                       float& temp_drift);
    };
    
    /**
     * @brief GPS health monitoring
     */
    class GPS_HealthMonitor {
    public:
        /**
         * @brief Monitor GPS signal quality and geometry
         * 
         * @param[out] signal_strength Average signal strength (dBHz)
         * @param[out] geometric_dop Geometric dilution of precision
         * @param[out] multipath_detected Multipath interference flag
         * @return Health status based on signal quality
         */
        HealthStatus monitor_signal_quality(float& signal_strength,
                                          float& geometric_dop,
                                          bool& multipath_detected);
        
        /**
         * @brief Monitor GPS position consistency and jumps
         * 
         * @param[out] position_variance Position variance estimate
         * @param[out] velocity_consistency Velocity consistency metric
         * @return Health status based on consistency analysis
         */
        HealthStatus monitor_consistency(float& position_variance,
                                       float& velocity_consistency);
    };
};
```

### Health Monitoring Parameters

| Parameter | Threshold | Action | Impact |
|-----------|-----------|--------|--------|
| **IMU_ACCEL_VIBE** | 30 m/s²/s | Warning message | Medium - Navigation accuracy |
| **IMU_GYRO_VIBE** | 25 rad/s/s | Warning message | High - Attitude control |
| **GPS_HDOP_GOOD** | 2.0 | Position valid | Critical - Navigation accuracy |
| **GPS_HDOP_MAX** | 5.0 | Position invalid | Critical - Safety limit |
| **COMPASS_DEV_MAX** | 45° | Health warning | High - Heading accuracy |

## Data Fusion Integration

### Overview

Data fusion integration combines multiple sensor inputs through the Extended Kalman Filter (EKF) to provide optimal state estimation. The fusion process handles sensor timing differences, noise characteristics, and measurement uncertainties to produce accurate navigation solutions.

### EKF Integration Framework

```cpp
/**
 * @brief Extended Kalman Filter integration for sensor fusion
 * 
 * @details EKF integration provides optimal state estimation by combining
 *          multiple sensor inputs with appropriate weighting based on
 *          measurement uncertainties and sensor characteristics.
 */
class EKF_SensorFusion {
public:
    /**
     * @brief EKF state vector components
     */
    struct EKF_State {
        Vector3f position_ned;      ///< North-East-Down position (m)
        Vector3f velocity_ned;      ///< North-East-Down velocity (m/s)
        Quaternion attitude;        ///< Attitude quaternion
        Vector3f angular_rate;      ///< Body angular rates (rad/s)
        Vector3f accel_bias;        ///< Accelerometer bias estimate
        Vector3f gyro_bias;         ///< Gyroscope bias estimate
        Vector3f mag_field_ned;     ///< Magnetic field vector (NED)
        Vector2f wind_velocity;     ///< Wind velocity estimate (m/s)
        float terrain_height;       ///< Terrain height estimate (m)
    };
    
    /**
     * @brief Sensor measurement integration
     * 
     * @param measurement_type Type of sensor measurement
     * @param measurement_data Sensor measurement vector
     * @param measurement_noise Measurement noise covariance
     * @param timestamp_ms Measurement timestamp
     * @return true if measurement was successfully integrated
     * 
     * @note EKF handles measurement delays and out-of-sequence data
     */
    bool integrate_measurement(uint8_t measurement_type,
                              const VectorXf& measurement_data,
                              const MatrixXf& measurement_noise,
                              uint32_t timestamp_ms);
    
    /**
     * @brief Get current EKF state estimate
     * 
     * @param[out] state Current state estimate
     * @param[out] covariance State covariance matrix
     * @return true if state estimate is valid
     * 
     * @note State validity depends on sensor availability and health
     */
    bool get_state_estimate(EKF_State& state, MatrixXf& covariance);
    
    /**
     * @brief EKF health and consistency monitoring
     * 
     * @param[out] innovation_variance Innovation test results
     * @param[out] pos_accuracy Position accuracy estimate (m)
     * @param[out] vel_accuracy Velocity accuracy estimate (m/s)
     * @return EKF health status
     */
    HealthStatus get_ekf_health(float& innovation_variance,
                               float& pos_accuracy,
                               float& vel_accuracy);
};
```

### Sensor Fusion Timing

| Sensor | Update Rate | EKF Processing | Delay Compensation |
|--------|-------------|----------------|-------------------|
| **IMU** | 400-1000Hz | Prediction step | Real-time processing |
| **GPS** | 5-20Hz | Position update | 200ms delay buffer |
| **Compass** | 10-100Hz | Heading update | 50ms delay buffer |
| **Barometer** | 50Hz | Altitude update | 20ms delay buffer |
| **Range Finder** | 20Hz | Height update | 100ms delay buffer |
| **Optical Flow** | 20Hz | Velocity update | 100ms delay buffer |

## Troubleshooting Guide

### Common Sensor Issues

#### IMU Problems

**Symptom: High vibration warnings**
- **Cause**: Mechanical vibration, loose mounting, imbalanced propellers
- **Diagnosis**: Check IMU vibration levels in telemetry logs
- **Solution**: Improve vibration isolation, secure mounting, balance rotating components
- **Prevention**: Regular mechanical inspection, proper mounting techniques

**Symptom: Attitude drift or instability**
- **Cause**: IMU calibration issues, temperature effects, electrical interference
- **Diagnosis**: Compare multiple IMU instances, check temperature correlation
- **Solution**: Recalibrate IMU, improve thermal management, check electrical connections
- **Prevention**: Regular calibration schedule, environmental monitoring

#### GPS Issues

**Symptom: Poor GPS accuracy or no fix**
- **Cause**: Satellite visibility, multipath, interference, antenna issues
- **Diagnosis**: Check satellite count, HDOP values, signal strength
- **Solution**: Improve antenna placement, reduce interference sources, use ground plane
- **Prevention**: Proper antenna installation, regular signal quality monitoring

**Symptom: GPS position jumps**
- **Cause**: Satellite changes, atmospheric effects, poor receiver quality
- **Diagnosis**: Monitor position consistency, velocity correlation
- **Solution**: Use multiple GPS receivers, implement position filtering
- **Prevention**: Quality GPS hardware, proper configuration

#### Compass Problems

**Symptom: Compass heading errors**
- **Cause**: Magnetic interference, poor calibration, hard/soft iron effects
- **Diagnosis**: Perform compass health check, interference detection
- **Solution**: Recalibrate compass, relocate sensor, reduce magnetic interference
- **Prevention**: Proper sensor placement, regular calibration, interference monitoring

**Symptom: Compass calibration failure**
- **Cause**: Insufficient rotation during calibration, high interference
- **Diagnosis**: Check calibration sample distribution, interference levels
- **Solution**: Perform calibration in magnetically clean area, full rotation coverage
- **Prevention**: Designated calibration area, proper calibration procedure

### Diagnostic Tools

```cpp
/**
 * @brief Sensor diagnostic and troubleshooting utilities
 * 
 * @details Provides diagnostic tools for sensor troubleshooting including
 *          data analysis, health reporting, and configuration validation.
 */
class Sensor_Diagnostics {
public:
    /**
     * @brief Generate comprehensive sensor health report
     * 
     * @param[out] report_text Formatted diagnostic report
     * @return Number of issues found
     * 
     * @note Report includes all sensor types and health metrics
     */
    uint8_t generate_health_report(String& report_text);
    
    /**
     * @brief Validate sensor configuration parameters
     * 
     * @param[out] config_errors List of configuration issues
     * @return Number of configuration errors found
     * 
     * @note Checks parameter ranges, compatibility, and completeness
     */
    uint8_t validate_configuration(Vector<String>& config_errors);
    
    /**
     * @brief Sensor data logging for analysis
     * 
     * @param sensor_mask Bitmask of sensors to log
     * @param duration_sec Logging duration in seconds
     * @return true if logging started successfully
     * 
     * @note High-rate logging may affect system performance
     */
    bool start_diagnostic_logging(uint32_t sensor_mask, uint16_t duration_sec);
};
```

### Performance Optimization

#### Update Rate Optimization

```cpp
/**
 * @brief Sensor update rate optimization guidelines
 * 
 * @details Optimal sensor update rates balance performance with system
 *          resources. Higher rates improve performance but increase CPU load.
 */
struct UpdateRateOptimization {
    // Recommended update rates for different vehicle types
    struct RateRecommendations {
        uint16_t imu_rate_hz;       ///< IMU update rate (Hz)
        uint8_t gps_rate_hz;        ///< GPS update rate (Hz)
        uint8_t compass_rate_hz;    ///< Compass update rate (Hz)
        uint8_t rangefinder_rate_hz;///< Range finder update rate (Hz)
    };
    
    /**
     * @brief Get recommended rates for vehicle type
     * 
     * @param vehicle_type Type of vehicle (rover, boat, etc.)
     * @param performance_level Desired performance level (basic/standard/high)
     * @return Recommended sensor update rates
     */
    static RateRecommendations get_recommended_rates(uint8_t vehicle_type,
                                                   uint8_t performance_level);
};
```

## Integration Examples

### Basic Sensor Setup

```cpp
/**
 * @brief Example: Basic rover sensor configuration
 * 
 * @details Minimal sensor setup for basic autonomous rover operation
 *          including IMU, GPS, and compass integration.
 */
void setup_basic_sensors() {
    // IMU configuration
    // Set primary IMU and basic filtering
    // INS_USE = 1 (use first IMU)
    // INS_GYRO_FILTER = 20 (20Hz low-pass filter)
    
    // GPS configuration  
    // GPS_TYPE = 1 (Auto detection)
    // GPS_MIN_ELEV = -100 (use all satellites)
    
    // Compass configuration
    // COMPASS_USE = 1 (enable compass)
    // COMPASS_AUTODEC = 1 (automatic declination)
    
    // Enable basic sensor health monitoring
    // Enable pre-arm sensor checks
}
```

### Advanced Multi-Sensor Setup

```cpp
/**
 * @brief Example: Advanced multi-sensor rover configuration
 * 
 * @details Comprehensive sensor setup with redundancy, range finding,
 *          and wheel encoder integration for high-performance operation.
 */
void setup_advanced_sensors() {
    // Dual IMU configuration with redundancy
    // INS_USE = 1, INS_USE2 = 1 (enable dual IMU)
    // INS_ENABLE_MASK = 3 (enable first two IMUs)
    
    // Dual GPS with RTK capability
    // GPS_TYPE = 1, GPS_TYPE2 = 1 (dual GPS)
    // GPS_AUTO_SWITCH = 1 (automatic switching)
    
    // Multiple compass instances
    // COMPASS_USE = 1, COMPASS_USE2 = 1, COMPASS_USE3 = 1
    // COMPASS_EXTERNAL = 1 (prefer external compass)
    
    // Range finder array configuration
    // RNGFND1_TYPE = 8 (LightWare Serial)
    // RNGFND2_TYPE = 20 (TFmini LiDAR)
    // Configure mounting orientations
    
    // Wheel encoder setup
    // WENC_TYPE = 1 (Quadrature encoder)
    // WENC_CPR = 2048 (counts per revolution)
    // WENC_RADIUS = 0.08 (wheel radius in meters)
    
    // Environmental sensors
    // Enable wind sensor and temperature monitoring
    // Configure atmospheric pressure extended monitoring
    
    // Advanced health monitoring
    // Enable all sensor health checks and failover
    // Configure sensor fusion parameters
}
```

## Conclusion

The ArduPilot Rover sensor integration framework provides comprehensive support for autonomous ground vehicle navigation through a robust, scalable, and maintainable sensor ecosystem. The modular architecture enables easy integration of new sensor types while maintaining real-time performance and safety requirements.

Key strengths of the sensor integration framework include:

- **Comprehensive Sensor Support**: Wide variety of sensor types and manufacturers supported
- **Real-time Performance**: Deterministic timing and low-latency processing
- **Robust Health Monitoring**: Continuous sensor health assessment and automatic failover
- **Flexible Configuration**: Extensive parameter set for customization and optimization
- **Advanced Fusion**: Sophisticated EKF integration for optimal state estimation

For additional information and support:
- **Documentation**: Complete parameter reference in ArduPilot documentation
- **Community**: Active community support through forums and Discord
- **Development**: Open source development on GitHub with regular updates
- **Commercial Support**: Professional support available through ArduPilot partners

---

**Document Version**: 1.0  
**Last Updated**: 2024  
**Maintainer**: ArduPilot Development Team  
**License**: GNU General Public License v3.0