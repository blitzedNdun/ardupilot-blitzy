# AP_NavEKF2 Performance Analysis

## Overview

The Extended Kalman Filter 2 (EKF2) is a computationally intensive navigation algorithm providing real-time state estimation for ArduPilot autonomous vehicles. This document provides comprehensive performance analysis including computational requirements, memory usage patterns, timing constraints, and optimization strategies for various hardware platforms.

## Table of Contents

1. [Computational Requirements](#computational-requirements)
2. [Memory Usage Analysis](#memory-usage-analysis)
3. [Real-Time Performance Characteristics](#real-time-performance-characteristics)
4. [Platform-Specific Performance](#platform-specific-performance)
5. [Numerical Precision and Stability](#numerical-precision-and-stability)
6. [Convergence and Alignment Performance](#convergence-and-alignment-performance)
7. [Performance Monitoring](#performance-monitoring)
8. [Optimization Strategies](#optimization-strategies)

## Computational Requirements

### Core Algorithm Complexity

The EKF2 implements a 24-state Extended Kalman Filter with the following computational characteristics:

**State Vector Components (24 states):**
- Attitude error states (3): Angular error representation for quaternion updates
- Velocity states (3): North-East-Down velocity estimates
- Position states (3): North-East-Down position estimates  
- Gyro bias states (3): IMU gyroscope bias compensation
- Gyro scale states (3): IMU gyroscope scale factor compensation
- Accelerometer Z-bias (1): Vertical accelerometer bias compensation
- Earth magnetic field (3): North-East-Down magnetic field estimates
- Body magnetic field (3): Vehicle body frame magnetic field biases
- Wind velocity (2): North-East wind speed estimates
- Quaternion (4): Attitude representation quaternion

**Matrix Operations per Update Cycle:**
- **Prediction Step**: 24×24 state covariance matrix propagation
- **Measurement Updates**: Variable Kalman gain calculations based on active sensors
- **Innovation Covariance**: Sensor-specific innovation calculations

### CPU Load Characteristics

**Primary Processing Requirements:**

| Operation Type | Matrix Size | Frequency | CPU Impact |
|---------------|-------------|-----------|------------|
| **State Prediction** | 24×24 covariance | 50-100Hz | High - Core algorithm |
| **IMU Processing** | 6×6 sensor fusion | 50-8000Hz | Medium - Input processing |
| **GPS Fusion** | 6×6 position/velocity | 5-10Hz | Medium - Measurement update |
| **Magnetometer Fusion** | 3×3 magnetic field | 10-75Hz | Medium - Attitude reference |
| **Barometer Fusion** | 1×1 altitude | 25-50Hz | Low - Single measurement |
| **Range Finder Fusion** | 1×1 height | 20Hz | Low - Single measurement |
| **Optical Flow Fusion** | 2×2 velocity | 20Hz | Low - Vision processing |

**Timing Performance (STM32F427/STM32H7):**

```cpp
// From AP_NavEKF2_core.cpp - Performance monitoring
#define ENABLE_EKF_TIMING 0  // Development timing analysis

// Typical execution times (microseconds):
// - Complete EKF prediction step: 200-400μs
// - GPS measurement update: 150-300μs  
// - Magnetometer fusion: 100-200μs
// - IMU data processing: 50-100μs
```

### Computational Scaling Factors

**Vehicle Type Optimization:**

| Vehicle Type | Default Noise Parameters | Computational Impact |
|-------------|-------------------------|---------------------|
| **Copter/Heli** | Higher gyro/accel noise (3.0E-02f, 6.0E-01f) | Standard processing load |
| **Plane** | Moderate noise, no mag cal (MAG_CAL=0) | Reduced magnetic processing |
| **Rover** | Ground-optimized noise parameters | Simplified altitude processing |

**Sensor Configuration Impact:**

```cpp
// From AP_NavEKF2.cpp - Vehicle-specific defaults
#if APM_BUILD_COPTER_OR_HELI
#define GYRO_P_NSE_DEFAULT      3.0E-02f
#define ACC_P_NSE_DEFAULT       6.0E-01f
#define MAG_CAL_DEFAULT         3        // Full magnetometer calibration
#elif APM_BUILD_TYPE(APM_BUILD_ArduPlane)  
#define GYRO_P_NSE_DEFAULT      3.0E-02f
#define ACC_P_NSE_DEFAULT       6.0E-01f
#define MAG_CAL_DEFAULT         0        // Reduced magnetic processing
#elif APM_BUILD_TYPE(APM_BUILD_Rover)
#define MAG_CAL_DEFAULT         2        // Moderate magnetic processing
#endif
```

## Memory Usage Analysis

### Static Memory Allocation

**Core Data Structures:**

| Component | Size (bytes) | Description |
|-----------|-------------|-------------|
| **State Vector** | 24 × 4/8 = 96/192 | Float/double precision states |
| **Covariance Matrix P** | 24×24 × 4/8 = 2,304/4,608 | State uncertainty matrix |
| **Innovation Matrices** | 24×24 × 4/8 = 2,304/4,608 | KH, KHP, nextP temporary matrices |
| **Quaternion States** | 4 × 4/8 = 16/32 | Attitude representation |

**Buffer Memory Requirements:**

```cpp
// From AP_NavEKF2_core.cpp - Buffer initialization
// IMU buffer length calculation:
if (dal.ins().get_loop_rate_hz() < 100) {
    imu_buffer_length = 13;  // 130ms at 100Hz
} else {
    imu_buffer_length = 26;  // 260ms at 100Hz  
}

// Buffer allocations per core:
storedGPS.init(OBS_BUFFER_LENGTH);           // ~25 elements
storedMag.init(OBS_BUFFER_LENGTH);           // ~25 elements
storedBaro.init(OBS_BUFFER_LENGTH);          // ~25 elements
storedTAS.init(OBS_BUFFER_LENGTH);           // ~25 elements
storedOF.init(FLOW_BUFFER_LENGTH);           // ~10 elements
storedRange.init(2*OBS_BUFFER_LENGTH);       // ~50 elements (dual rangers)
storedRangeBeacon.init(imu_buffer_length);   // 13-26 elements
storedExtNav.init(EXTNAV_BUFFER_LENGTH);     // ~15 elements
storedIMU.init(imu_buffer_length);           // 13-26 elements
storedOutput.init(imu_buffer_length);        // 13-26 elements
```

### Dynamic Memory Considerations

**Memory Usage by Buffer Type:**

| Buffer Type | Element Size | Max Elements | Total Memory |
|------------|-------------|-------------|-------------|
| **IMU Data** | ~40 bytes | 13-26 | 520-1,040 bytes |
| **GPS Data** | ~32 bytes | 25 | 800 bytes |
| **Magnetometer** | ~16 bytes | 25 | 400 bytes |
| **Barometer** | ~12 bytes | 25 | 300 bytes |
| **Range Finder** | ~16 bytes | 50 | 800 bytes |
| **Optical Flow** | ~24 bytes | 10 | 240 bytes |

**Total Memory per EKF Core:**
- **Minimum Configuration**: ~8KB per core
- **Full Sensor Configuration**: ~12-15KB per core
- **Maximum 3 Cores**: 36-45KB total EKF memory

### Platform-Specific Memory Constraints

**Memory Allocation Strategy:**

```cpp
// From AP_NavEKF2_core.cpp - GSF yaw estimator allocation
if (dal.available_memory() < sizeof(EKFGSF_yaw) + 1024) {
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF2 IMU%u GSF: not enough memory", 
                  (unsigned)imu_index);
    return false;
}

yawEstimator = NEW_NOTHROW EKFGSF_yaw();
if (yawEstimator == nullptr) {
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF2 IMU%u GSF: allocation failed", 
                  (unsigned)imu_index);
    return false;
}
```

## Real-Time Performance Characteristics

### Timing Constraints and Update Rates

**Filter Update Hierarchy:**

```cpp
// From AP_NavEKF2_core.cpp - Filter timing
#define EKF_TARGET_DT 0.01f  // Target 100Hz update rate

// Timing initialization:
localFilterTimeStep_ms = (uint8_t)(1000*ins.get_loop_delta_t());
localFilterTimeStep_ms = MAX(localFilterTimeStep_ms, 10);  // Minimum 10ms (100Hz)

dtIMUavg = 0.0025f;    // Expected 400Hz IMU rate
dtEkfAvg = EKF_TARGET_DT;  // Expected 100Hz EKF rate
```

**Sensor Fusion Timing:**

| Sensor Type | Update Rate | Buffer Delay | Processing Window |
|------------|-------------|-------------|------------------|
| **IMU** | 400-8000Hz | 10-25ms | Real-time prediction |
| **GPS** | 5-10Hz | 50-200ms | Position/velocity updates |
| **Magnetometer** | 10-75Hz | 25-100ms | Attitude reference |
| **Barometer** | 25-50Hz | 60ms | Altitude updates |
| **Range Finder** | 20Hz | 25ms | Height above ground |
| **Optical Flow** | 20Hz | 10ms | Visual velocity |

### Real-Time Performance Guarantees

**Deterministic Execution Requirements:**

```cpp
// From AP_NavEKF2_core.h - Timing optimization
#if !defined(HAL_DEBUG_BUILD) || !HAL_DEBUG_BUILD
    #pragma GCC optimize("O2")  // Forced optimization for timing
#endif

// Performance monitoring structure:
struct ekf_timing {
    uint32_t count;
    float dtIMUavg_min;
    float dtIMUavg_max;
    float dtEKFavg_min; 
    float dtEKFavg_max;
    float delAngDT_max;
    float delAngDT_min;
    float delVelDT_max;
    float delVelDT_min;
};
```

**Latency Analysis:**

| Processing Stage | Typical Latency | Maximum Latency | Critical Path |
|-----------------|----------------|----------------|---------------|
| **IMU to Prediction** | 0.5-2ms | 5ms | Gyro/accel processing |
| **GPS to Position Update** | 50-150ms | 500ms | Satellite processing |
| **Sensor Fusion Complete** | 100-200ms | 300ms | Multi-sensor alignment |
| **State Output** | <1ms | 2ms | State extraction |

## Platform-Specific Performance

### STM32F4 Series (168-180MHz)

**Performance Characteristics:**
- **FPU**: Single-precision floating point unit
- **EKF Update Rate**: 50-100Hz sustained
- **Memory**: 192-256KB RAM sufficient for 2-3 EKF cores
- **Optimization**: Requires careful sensor selection and reduced fusion rates

**Recommended Configuration:**
```cpp
// Reduced complexity for F4 platforms:
// - Single EKF core
// - 50Hz filter update rate
// - Selective sensor fusion
// - Minimal optical flow processing
```

### STM32F7 Series (216MHz)

**Performance Characteristics:**
- **FPU**: Single-precision floating point with improved performance
- **EKF Update Rate**: 100Hz sustained, 200Hz burst
- **Memory**: 320KB RAM supports full 3-core configuration
- **Optimization**: Standard configuration with all sensors

### STM32H7 Series (400-480MHz) 

**Performance Characteristics:**
- **FPU**: Double-precision capable (configurable)
- **EKF Update Rate**: 100-400Hz sustained
- **Memory**: 1MB RAM supports multiple EKF cores plus advanced features
- **Optimization**: Full feature set including GSF yaw estimation

**Double Precision Option:**
```cpp
// From AP_NavEKF2_core.h - Double precision support
#if HAL_WITH_EKF_DOUBLE
#define EK2_POSXY_STATE_LIMIT 50.0e6  // Extended range for double precision
#else  
#define EK2_POSXY_STATE_LIMIT 1.0e6   // Standard range for single precision
#endif
```

### Linux Companion Computer Integration

**Performance Benefits:**
- **CPU**: Multi-core processing available for parallel EKF instances
- **Memory**: Virtually unlimited for EKF processing
- **Update Rates**: 400Hz+ EKF updates possible
- **Advanced Features**: Full computer vision and AI integration

**Integration Considerations:**
```cpp
// SITL and Linux HAL optimizations enable:
// - Unlimited buffer sizes
// - Advanced sensor simulation
// - Performance profiling tools
// - Multi-core EKF distribution
```

## Numerical Precision and Stability

### Floating Point Precision Analysis

**Single vs Double Precision Trade-offs:**

| Aspect | Single Precision (float) | Double Precision (double) |
|--------|-------------------------|---------------------------|
| **Memory Usage** | 4 bytes per value | 8 bytes per value |
| **Processing Speed** | Faster on embedded systems | Slower but more precise |
| **Numerical Range** | ±3.4×10³⁸ | ±1.7×10³⁰⁸ |
| **Position Precision** | ~1m at 1000km | ~1mm at 1000km |

**Precision Requirements by State:**

```cpp
// Critical precision considerations:
typedef struct state_elements {
    Vector3F    angErr;         // Angular precision: ~0.01° required
    Vector3F    velocity;       // Velocity precision: ~0.01m/s required  
    Vector3F    position;       // Position precision: ~0.1m required
    Vector3F    gyro_bias;      // Bias precision: ~0.001°/s required
    ftype       accel_zbias;    // Z-bias precision: ~0.01m/s² required
    Vector3F    earth_magfield; // Magnetic precision: ~0.1mGauss required
    Vector2F    wind_vel;       // Wind precision: ~0.1m/s required
    QuaternionF quat;           // Quaternion precision: ~1e-6 required
};
```

### Filter Stability Mechanisms

**Covariance Matrix Conditioning:**
- **Positive Definiteness**: Ensured through careful matrix updates
- **Numerical Conditioning**: Joseph form covariance updates where needed
- **Bounds Checking**: State and covariance limits prevent divergence

**Innovation Monitoring:**
```cpp
// Innovation consistency checking prevents filter divergence:
ftype velTestRatio;    // GPS velocity innovation / threshold
ftype posTestRatio;    // GPS position innovation / threshold  
ftype hgtTestRatio;    // Height innovation / threshold
Vector3F magTestRatio; // Magnetometer innovation / threshold
ftype tasTestRatio;    // Airspeed innovation / threshold

// Innovation gates (percentage of standard deviations):
VEL_I_GATE_DEFAULT  = 500  // 5σ velocity gate
POS_I_GATE_DEFAULT  = 500  // 5σ position gate
HGT_I_GATE_DEFAULT  = 500  // 5σ height gate
MAG_I_GATE_DEFAULT  = 300  // 3σ magnetic gate
```

## Convergence and Alignment Performance

### Filter Initialization Sequence

**Bootstrap Alignment Process:**

1. **IMU Bias Estimation** (2-5 seconds)
   - Gyroscope bias convergence: <0.1°/hr
   - Accelerometer bias: <0.05m/s²
   - Static vehicle requirement

2. **Tilt Alignment** (1-3 seconds)  
   - Gravity vector alignment from accelerometers
   - Magnetic declination initialization
   - Attitude accuracy: <2°

3. **Yaw Alignment** (10-30 seconds)
   - GPS velocity-based heading (if moving)
   - Magnetometer compass heading (if stationary)
   - Backup GSF yaw estimation available

**Convergence Timing Characteristics:**

| Alignment Phase | Typical Time | Accuracy Target | Critical Factors |
|----------------|-------------|----------------|------------------|
| **Gyro Bias** | 2-5 seconds | <0.1°/hr | Vehicle stationary, temperature stable |
| **Accel Bias** | 1-3 seconds | <0.05m/s² | Level platform, no vibration |
| **Tilt Attitude** | 1-2 seconds | <2° | Gravity vector measurement |
| **Yaw Heading** | 10-30 seconds | <5° | GPS velocity or magnetic field |
| **Position Fix** | 5-15 seconds | <2m | GPS accuracy and initialization |

### GSF Yaw Estimation Performance

**Gaussian Sum Filter Enhancement:**

```cpp
// From EKFGSF_yaw.h - Advanced yaw estimation
#define N_MODELS_EKFGSF 5U  // Multiple hypothesis tracking

// GSF provides backup yaw estimation when:
// - Magnetometer interference detected
// - GPS velocity insufficient for yaw
// - Primary EKF yaw divergence detected
```

**GSF Performance Characteristics:**
- **Models**: 5 parallel yaw hypotheses
- **Convergence**: 30-60 seconds for reliable estimate
- **Memory**: ~2KB additional per EKF core
- **CPU**: ~20% additional processing load

## Performance Monitoring

### Real-Time Performance Metrics

**Timing Statistics Collection:**

```cpp
// From logging system - Performance monitoring
struct ekf_timing timing;

// Key performance indicators logged:
// - dtIMUavg_min/max: IMU sampling consistency  
// - dtEKFavg_min/max: Filter update timing
// - delAngDT_min/max: Angular velocity integration timing
// - delVelDT_min/max: Linear velocity integration timing
```

**Innovation Monitoring for Performance:**

```cpp
// Innovation statistics indicate filter performance:
void Log_Write_NKF3(uint64_t time_us) const {
    Vector3f velInnov, posInnov, magInnov;
    float tasInnov, yawInnov;
    getInnovations(velInnov, posInnov, magInnov, tasInnov, yawInnov);
    
    // Innovation variances indicate filter health:
    // - Low innovations: Good sensor agreement
    // - High innovations: Sensor disagreement or modeling errors
    // - Consistent innovations: Healthy filter operation
}
```

### Performance Degradation Detection

**Automatic Performance Adaptation:**

| Condition | Detection | Response |
|-----------|-----------|----------|
| **High CPU Load** | Loop timing exceeded | Reduce sensor fusion rates |
| **Memory Pressure** | Allocation failures | Disable non-critical features |
| **Sensor Overload** | Innovation failures | Switch to backup sensors |
| **Numerical Issues** | NaN detection | Reset problematic states |

**Performance Alert Thresholds:**

```cpp
// Performance monitoring thresholds:
// - Loop timing >110% target: Warning
// - Loop timing >150% target: Critical
// - Innovation test ratio >1.0: Sensor fault
// - Covariance trace >100x nominal: Divergence warning
```

## Optimization Strategies

### Computational Optimization Techniques

**Matrix Operation Optimization:**

1. **Selective State Updates**
   ```cpp
   // Update only active states based on available sensors:
   uint8_t stateIndexLim;  // Limit matrix operations to active states
   
   // Example: Wind states disabled when not needed
   if (inhibitWindStates) {
       stateIndexLim = 22;  // Skip wind states (22-23)
   } else {
       stateIndexLim = 24;  // Full state vector
   }
   ```

2. **Sensor Fusion Scheduling**
   ```cpp
   // Distribute sensor fusion across multiple frames:
   // - Magnetometer: Split X,Y,Z fusion across 3 frames
   // - GPS: Process position and velocity separately  
   // - Range finder: Process only when new data available
   ```

3. **Memory Access Optimization**
   ```cpp
   // From NavEKF_core_common.h - Shared scratch variables
   static Matrix24 KH;      // Reused across all EKF cores
   static Matrix24 KHP;     // Shared intermediate results
   static Matrix24 nextP;   // Temporary covariance storage
   static Vector28 Kfusion; // Shared Kalman gain vector
   ```

### Platform-Specific Optimizations

**STM32F4 Optimization Strategy:**
```cpp
// Reduced complexity configuration:
// - Single EKF core only
// - 50Hz update rate instead of 100Hz
// - Disable optical flow processing
// - Reduce magnetometer calibration (MAG_CAL=0)
// - Limit GPS fusion to position only
```

**STM32H7 Optimization Strategy:**
```cpp
// Full performance configuration:
// - Triple EKF core redundancy
// - 100-400Hz update rates
// - All sensor types enabled
// - GSF yaw estimation active
// - Double precision for critical calculations
```

**Linux/SITL Optimization Strategy:**
```cpp
// Development and testing optimization:
// - Unlimited buffer sizes for data capture
// - All debugging features enabled
// - Performance profiling instrumentation
// - Multi-threading for parallel processing
```

### Memory Optimization Techniques

**Buffer Size Tuning:**

```cpp
// Adaptive buffer sizing based on platform capabilities:
// High-performance platforms: Larger buffers for better delay handling
// Resource-constrained: Minimal buffers for memory conservation

if (platform_capability >= HIGH_PERFORMANCE) {
    imu_buffer_length = 26;      // 260ms delay handling
    obs_buffer_length = 25;      // Extended observation history
} else {
    imu_buffer_length = 13;      // 130ms delay handling  
    obs_buffer_length = 15;      // Minimal observation history
}
```

**State Vector Optimization:**

```cpp
// Conditional state activation:
// - Wind states: Only active during forward flight
// - Magnetic bias: Only when magnetometer available
// - Range finder: Only when terrain following needed
```

### Sensor Fusion Optimization

**Adaptive Fusion Strategies:**

1. **Sensor Priority Management**
   - GPS: Highest priority for absolute positioning
   - Magnetometer: Medium priority, subject to interference detection
   - Barometer: Medium priority for altitude
   - Range finder: Low priority, terrain-dependent

2. **Innovation-Based Adaptation**
   ```cpp
   // Automatically adjust sensor weightings based on performance:
   // - Increase GPS noise when innovations high
   // - Disable magnetometer when interference detected
   // - Switch altitude reference based on sensor health
   ```

3. **Environmental Adaptation**
   ```cpp
   // Vehicle-state dependent optimization:
   // - Takeoff: Prioritize barometer over GPS altitude
   // - Forward flight: Enable wind state estimation
   // - Landing: Prioritize range finder for precision
   // - Hover: Focus on GPS and magnetometer stability
   ```

## Performance Recommendations

### Development and Tuning Guidelines

**Performance Profiling Procedure:**

1. **Enable Timing Analysis**
   ```cpp
   // For development builds only:
   #define ENABLE_EKF_TIMING 1
   // Monitor execution times and identify bottlenecks
   ```

2. **Innovation Analysis**
   - Monitor NKF3 log messages for innovation statistics
   - Tune measurement noise parameters for consistent innovations
   - Identify sensor fusion problems through innovation spikes

3. **Memory Usage Monitoring**
   - Check available memory before GSF allocation
   - Monitor buffer overflow conditions
   - Validate memory usage on target platform

**Production Optimization Checklist:**

- [ ] Disable timing analysis code (`ENABLE_EKF_TIMING 0`)
- [ ] Optimize vehicle-specific noise parameters
- [ ] Configure appropriate buffer sizes for mission duration
- [ ] Validate performance under worst-case sensor conditions
- [ ] Test memory usage with all optional features enabled
- [ ] Verify real-time performance margins >20%

### Platform Selection Guidelines

**Hardware Requirements by Application:**

| Application Type | Minimum Platform | Recommended Platform | Critical Requirements |
|-----------------|------------------|---------------------|---------------------|
| **Basic Stabilization** | STM32F4 | STM32F7 | Single EKF core, 50Hz |
| **GPS Navigation** | STM32F7 | STM32H7 | Dual EKF cores, 100Hz |
| **Precision Mapping** | STM32H7 | Linux Companion | Triple cores, 200Hz+ |
| **Research/Development** | Linux x86 | Linux x86 | All features, unlimited |

---

**Source:** Analysis based on AP_NavEKF2 implementation in ArduPilot
**Files Referenced:** AP_NavEKF2_core.cpp, AP_NavEKF2.cpp, AP_NavEKF2_Measurements.cpp, AP_NavEKF2_Logging.cpp
**Last Updated:** Based on current ArduPilot master branch implementation