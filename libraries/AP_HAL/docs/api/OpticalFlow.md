# AP_HAL::OpticalFlow API Documentation

## Overview

The AP_HAL::OpticalFlow interface provides a standardized abstraction for optical flow sensors used in motion estimation and navigation systems. This interface enables integration of various optical flow sensor hardware through a unified API that supports pixel flow measurements, gyroscope integration, and sensor quality reporting.

## Architecture

```mermaid
classDiagram
    class OpticalFlow {
        <<interface>>
        +init() void
        +read(Data_Frame& frame) bool
        +push_gyro(float gyro_x, float gyro_y, float dt) void
        +push_gyro_bias(float gyro_bias_x, float gyro_bias_y) void
    }
    
    class Data_Frame {
        +pixel_flow_x_integral float
        +pixel_flow_y_integral float
        +gyro_x_integral float
        +gyro_y_integral float
        +delta_time uint32_t
        +quality uint8_t
    }
    
    OpticalFlow --> Data_Frame : uses
```

## Class Reference

### AP_HAL::OpticalFlow

**Brief:** Abstract base class providing standardized interface for optical flow sensors used in autonomous vehicle navigation and motion estimation systems.

**Details:** This interface abstracts optical flow sensor hardware, enabling consistent integration across different sensor types and manufacturers. The interface supports high-rate pixel flow measurements with integrated gyroscope data compensation for accurate motion estimation in navigation systems. Implementations must provide deterministic timing characteristics suitable for real-time control applications.

**Thread Safety:** Implementations must ensure thread-safe operation when called from interrupt contexts or multiple tasks.

**Integration Points:** Used by AP_OpticalFlow library for sensor-agnostic flow measurement processing.

---

### Data_Frame Class

**Brief:** Data structure containing integrated optical flow measurements and associated metadata for a single measurement frame.

**Details:** The Data_Frame structure encapsulates pixel flow measurements integrated over a specific time period, along with corresponding gyroscope data and quality metrics. This structure provides the fundamental data unit for optical flow-based motion estimation algorithms.

#### Member Variables

**pixel_flow_x_integral**
```cpp
float pixel_flow_x_integral
```
- **Description:** Integrated pixel flow in the X direction over the measurement period
- **Units:** Radians (accumulated angular displacement)
- **Range:** Typically -10.0 to +10.0 radians for normal flight operations
- **Precision:** Single precision floating point
- **Usage:** Primary measurement for lateral motion estimation

**pixel_flow_y_integral**
```cpp
float pixel_flow_y_integral
```
- **Description:** Integrated pixel flow in the Y direction over the measurement period
- **Units:** Radians (accumulated angular displacement)
- **Range:** Typically -10.0 to +10.0 radians for normal flight operations
- **Precision:** Single precision floating point
- **Usage:** Primary measurement for longitudinal motion estimation

**gyro_x_integral**
```cpp
float gyro_x_integral
```
- **Description:** Integrated gyroscope measurement in X axis over the same time period as pixel flow
- **Units:** Radians (accumulated angular velocity)
- **Range:** Unlimited, depends on vehicle dynamics
- **Precision:** Single precision floating point
- **Usage:** Compensates pixel flow measurements for vehicle rotation to improve motion estimation accuracy

**gyro_y_integral**
```cpp
float gyro_y_integral
```
- **Description:** Integrated gyroscope measurement in Y axis over the same time period as pixel flow
- **Units:** Radians (accumulated angular velocity)
- **Range:** Unlimited, depends on vehicle dynamics
- **Precision:** Single precision floating point
- **Usage:** Compensates pixel flow measurements for vehicle rotation to improve motion estimation accuracy

**delta_time**
```cpp
uint32_t delta_time
```
- **Description:** Integration time period for this measurement frame
- **Units:** Microseconds
- **Range:** 1,000 to 100,000 microseconds (1ms to 100ms typical)
- **Precision:** Microsecond resolution
- **Usage:** Enables conversion from integrated measurements to instantaneous rates

**quality**
```cpp
uint8_t quality
```
- **Description:** Measurement quality indicator reflecting sensor confidence in the flow data
- **Units:** Unitless quality metric
- **Range:** 0-255 (0 = invalid/no measurement, 255 = highest quality)
- **Precision:** 8-bit integer
- **Usage:** Allows navigation algorithms to weight measurements based on sensor confidence

---

## Method Reference

### init()

```cpp
/**
 * @brief Initialize optical flow sensor hardware and prepare for measurements
 * 
 * @details This method performs hardware-specific initialization including sensor
 *          configuration, calibration procedures, and communication interface setup.
 *          Must be called once during system startup before attempting to read
 *          measurements. Implementation should configure sensor for optimal
 *          performance based on expected flight conditions.
 * 
 * @return void
 * 
 * @note This method is called during HAL initialization at system startup
 * @warning Sensor may not be ready for measurements immediately after init()
 * 
 * @par Example:
 * @code
 * OpticalFlow* sensor = hal.opticalflow;
 * sensor->init();
 * // Wait for sensor stabilization before first read
 * @endcode
 */
virtual void init() = 0;
```

### read()

```cpp
/**
 * @brief Read integrated optical flow measurement data from sensor
 * 
 * @details Retrieves the latest accumulated optical flow measurements along with
 *          integrated gyroscope data and measurement quality indicators. This method
 *          should be called at regular intervals (typically 10-50Hz) to maintain
 *          continuous flow data for navigation algorithms. The method returns
 *          integrated measurements over the period since the last successful read.
 * 
 * @param[out] frame  Data_Frame structure to receive measurement data
 * 
 * @return true if new valid measurement data was retrieved, false if no new data
 *         available or sensor error detected
 * 
 * @note Measurements are typically integrated over 10-20ms periods
 * @warning Check return value before using frame data - invalid data indicated by false return
 * 
 * @par Example:
 * @code
 * OpticalFlow::Data_Frame frame;
 * if (sensor->read(frame)) {
 *     if (frame.quality > 128) {
 *         // Process high-quality measurement
 *         float flow_rate_x = frame.pixel_flow_x_integral / (frame.delta_time * 1e-6f);
 *         // Use compensated flow for motion estimation
 *     }
 * }
 * @endcode
 */
virtual bool read(Data_Frame& frame) = 0;
```

### push_gyro()

```cpp
/**
 * @brief Push gyroscope measurement data to optical flow sensor
 * 
 * @details Provides gyroscope measurements to the optical flow sensor for integration
 *          with pixel flow data. This enables the sensor to compensate for vehicle
 *          rotation and provide more accurate motion estimates. Gyro data should be
 *          pushed at high rate (typically 400Hz+) to maintain synchronization with
 *          optical flow measurements. The sensor internally integrates these measurements
 *          over the optical flow sampling period.
 * 
 * @param[in] gyro_x   Gyroscope measurement in X axis (rad/s)
 * @param[in] gyro_y   Gyroscope measurement in Y axis (rad/s)  
 * @param[in] dt       Time delta for this gyroscope measurement (seconds)
 * 
 * @return void
 * 
 * @note Called from main IMU processing loop at 400-8000Hz depending on configuration
 * @warning Must maintain timing synchronization with optical flow measurements
 * 
 * @par Example:
 * @code
 * // Called from IMU processing loop
 * Vector3f gyro = imu.get_gyro();
 * float dt = imu.get_delta_time();
 * sensor->push_gyro(gyro.x, gyro.y, dt);
 * @endcode
 */
virtual void push_gyro(float gyro_x, float gyro_y, float dt) = 0;
```

### push_gyro_bias()

```cpp
/**
 * @brief Update gyroscope bias correction values for improved measurement accuracy
 * 
 * @details Provides updated gyroscope bias estimates to the optical flow sensor for
 *          improved motion compensation accuracy. Gyroscope biases change with temperature
 *          and over time, so periodic updates improve the quality of rotation-compensated
 *          flow measurements. These bias values are subtracted from raw gyroscope
 *          measurements before integration with optical flow data.
 * 
 * @param[in] gyro_bias_x  Estimated gyroscope bias in X axis (rad/s)
 * @param[in] gyro_bias_y  Estimated gyroscope bias in Y axis (rad/s)
 * 
 * @return void
 * 
 * @note Bias estimates typically updated every 1-10 seconds by navigation filters
 * @warning Incorrect bias values degrade optical flow measurement accuracy
 * 
 * @par Example:
 * @code
 * // Called when EKF provides updated bias estimates
 * Vector3f gyro_bias = ekf.get_gyro_bias();
 * sensor->push_gyro_bias(gyro_bias.x, gyro_bias.y);
 * @endcode
 */
virtual void push_gyro_bias(float gyro_bias_x, float gyro_bias_y) = 0;
```

---

## Integration Guide

### Sensor Integration Workflow

The typical integration workflow for optical flow sensors follows this pattern:

```mermaid
sequenceDiagram
    participant Nav as Navigation System
    participant OF as OpticalFlow Interface
    participant HW as Hardware Sensor
    
    Note over Nav,HW: Initialization Phase
    Nav->>OF: init()
    OF->>HW: Configure sensor hardware
    HW-->>OF: Initialization complete
    
    Note over Nav,HW: Runtime Operation
    loop Every IMU Sample (400-8000Hz)
        Nav->>OF: push_gyro(gx, gy, dt)
        OF->>HW: Accumulate gyro data
    end
    
    loop Bias Updates (1-10Hz)
        Nav->>OF: push_gyro_bias(bias_x, bias_y)
        OF->>HW: Update bias correction
    end
    
    loop Flow Measurements (10-50Hz)
        Nav->>OF: read(frame)
        OF->>HW: Request integrated measurements
        HW-->>OF: Return flow + gyro integrals
        OF-->>Nav: Data_Frame with quality
        
        alt Quality Check
            Nav->>Nav: if (frame.quality > threshold)
            Nav->>Nav: Process flow for navigation
        else Low Quality
            Nav->>Nav: Discard measurement
        end
    end
```

### Motion Estimation Integration

```cpp
// Example integration with navigation system
class NavigationSystem {
private:
    AP_HAL::OpticalFlow* flow_sensor;
    
public:
    void update_optical_flow() {
        // Read latest optical flow measurement
        AP_HAL::OpticalFlow::Data_Frame frame;
        if (!flow_sensor->read(frame)) {
            return; // No new data available
        }
        
        // Quality gate - only use high-quality measurements
        if (frame.quality < 128) {
            return; // Insufficient measurement quality
        }
        
        // Convert integrated measurements to rates
        float dt_s = frame.delta_time * 1e-6f; // Convert microseconds to seconds
        float flow_rate_x = frame.pixel_flow_x_integral / dt_s;
        float flow_rate_y = frame.pixel_flow_y_integral / dt_s;
        
        // Gyro-compensated flow for improved accuracy
        float gyro_rate_x = frame.gyro_x_integral / dt_s;
        float gyro_rate_y = frame.gyro_y_integral / dt_s;
        
        // Use compensated flow measurements in Extended Kalman Filter
        ekf.update_optical_flow(flow_rate_x, flow_rate_y, 
                               gyro_rate_x, gyro_rate_y, dt_s);
    }
    
    void update_gyro_data(const Vector3f& gyro, float dt) {
        // Push high-rate gyro data to optical flow sensor
        flow_sensor->push_gyro(gyro.x, gyro.y, dt);
    }
    
    void update_gyro_bias(const Vector3f& bias) {
        // Update bias correction from EKF estimates
        flow_sensor->push_gyro_bias(bias.x, bias.y);
    }
};
```

### Performance Considerations

#### Timing Requirements

| Operation | Frequency | Timing Constraint | Impact of Delay |
|-----------|-----------|------------------|-----------------|
| **gyro data push** | 400-8000Hz | <1ms processing time | Reduced motion compensation accuracy |
| **flow measurement read** | 10-50Hz | <10ms total latency | Delayed navigation updates |
| **bias updates** | 1-10Hz | <100ms processing time | Gradual accuracy degradation |
| **initialization** | Once at startup | <1s completion time | Extended system startup delay |

#### Data Quality Assessment

```cpp
// Quality assessment guidelines for optical flow measurements
bool is_flow_data_usable(const AP_HAL::OpticalFlow::Data_Frame& frame) {
    // Check measurement quality threshold
    if (frame.quality < 128) {
        return false; // Below minimum quality threshold
    }
    
    // Validate integration time is reasonable
    if (frame.delta_time < 5000 || frame.delta_time > 50000) {
        return false; // Outside expected 5-50ms integration window
    }
    
    // Check for reasonable flow magnitude (prevents outliers)
    float flow_magnitude = sqrtf(frame.pixel_flow_x_integral * frame.pixel_flow_x_integral +
                                frame.pixel_flow_y_integral * frame.pixel_flow_y_integral);
    if (flow_magnitude > 1.0f) {
        return false; // Excessive flow may indicate sensor error
    }
    
    return true; // Measurement passes quality checks
}
```

### Common Integration Patterns

#### Pattern 1: Basic Flow Measurement
```cpp
// Simple optical flow reading with quality check
void read_optical_flow() {
    AP_HAL::OpticalFlow::Data_Frame frame;
    if (optical_flow->read(frame) && frame.quality > 100) {
        process_flow_measurement(frame);
    }
}
```

#### Pattern 2: Multi-Sensor Fusion
```cpp
// Integration with multiple navigation sensors
void update_navigation() {
    // Update optical flow with latest gyro data
    Vector3f gyro = imu.get_gyro();
    optical_flow->push_gyro(gyro.x, gyro.y, imu.get_delta_time());
    
    // Read and process optical flow
    AP_HAL::OpticalFlow::Data_Frame frame;
    if (optical_flow->read(frame)) {
        navigation_ekf.optical_flow_update(frame);
    }
    
    // Provide bias updates from EKF
    Vector3f bias = navigation_ekf.get_gyro_bias();
    optical_flow->push_gyro_bias(bias.x, bias.y);
}
```

#### Pattern 3: Error Recovery
```cpp
// Robust optical flow processing with error handling
class FlowProcessor {
    uint32_t last_good_measurement_time;
    uint32_t consecutive_bad_readings;
    
public:
    void process_flow() {
        AP_HAL::OpticalFlow::Data_Frame frame;
        
        if (!optical_flow->read(frame)) {
            handle_no_data();
            return;
        }
        
        if (frame.quality < quality_threshold) {
            consecutive_bad_readings++;
            if (consecutive_bad_readings > 10) {
                trigger_sensor_reset();
            }
            return;
        }
        
        // Good measurement received
        consecutive_bad_readings = 0;
        last_good_measurement_time = AP_HAL::millis();
        use_flow_measurement(frame);
    }
};
```

## Sensor Hardware Requirements

### Minimum Hardware Specifications

- **Frame Rate:** 10-50 Hz measurement capability
- **Resolution:** Minimum 30x30 pixel array for adequate flow detection
- **Field of View:** 42° minimum for effective motion detection
- **Communication Interface:** I2C, SPI, or UART with deterministic timing
- **Power Consumption:** <500mW typical for embedded flight applications
- **Operating Temperature:** -20°C to +70°C for aviation applications

### Integration Timing

- **Initialization Time:** <1 second from power-on to first valid measurement
- **Measurement Latency:** <20ms from motion to reported flow measurement
- **Gyro Integration:** Support for 400-8000Hz gyroscope data updates
- **Data Freshness:** New measurements available at sensor's native frame rate

## Implementation Notes

### Thread Safety Considerations

Implementations of the OpticalFlow interface must consider:

- **Interrupt Context:** Methods may be called from interrupt service routines
- **Multi-threading:** Multiple tasks may access sensor data simultaneously
- **Atomic Operations:** Use appropriate synchronization for shared state
- **Real-time Constraints:** Avoid blocking operations in time-critical paths

### Error Handling

- **Sensor Communication Failures:** Return false from read() method
- **Invalid Data Detection:** Set quality to 0 for suspicious measurements
- **Hardware Errors:** Log appropriate error messages for debugging
- **Graceful Degradation:** Continue operation with reduced functionality when possible

### Calibration Requirements

- **Factory Calibration:** Basic sensor calibration performed during manufacturing
- **Field Calibration:** Optional runtime calibration for optimal performance
- **Environmental Adaptation:** Automatic adjustment for lighting and surface conditions
- **Bias Correction:** Continuous gyroscope bias estimation and correction

---

## Related Documentation

- **AP_OpticalFlow Library:** High-level optical flow sensor management and processing
- **AP_HAL Documentation:** Hardware abstraction layer architecture and patterns
- **Navigation Integration:** EKF integration patterns for optical flow measurements
- **Sensor Driver Examples:** Reference implementations for common optical flow sensors

---

**Source Reference:** `libraries/AP_HAL/OpticalFlow.h`

**Last Updated:** Generated from source code analysis

**API Version:** Compatible with ArduPilot HAL interface standards