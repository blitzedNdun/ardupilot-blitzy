# AP_Motors Performance Tuning Guide

## Overview

This guide provides comprehensive performance optimization strategies for the AP_Motors library, covering motor control loop tuning, hardware protocol optimization, and troubleshooting procedures. The AP_Motors system manages real-time motor control at frequencies up to 8kHz, requiring careful optimization for different hardware configurations and operational requirements.

## Table of Contents

- [Motor Control Loop Performance](#motor-control-loop-performance)
- [PWM Update Rate Configuration](#pwm-update-rate-configuration)
- [ESC Protocol Selection](#esc-protocol-selection)
- [Thrust Linearization Tuning](#thrust-linearization-tuning)
- [Hardware-Specific Optimization](#hardware-specific-optimization)
- [Performance Monitoring](#performance-monitoring)
- [Troubleshooting Guide](#troubleshooting-guide)

## Motor Control Loop Performance

### Control Loop Architecture

The AP_Motors system implements a hierarchical control architecture with the primary performance-critical function `output_armed_stabilizing()` running at the configured motor update rate. This function performs:

- **Motor mixing calculations**: Combines roll, pitch, yaw, and throttle inputs
- **Thrust scaling and limiting**: Applies motor saturation protection
- **Compensation processing**: Battery voltage and air density corrections
- **Motor failure detection**: Monitors for motor imbalances

### Critical Performance Parameters

| Parameter | Range | Impact | Recommended Values |
|-----------|-------|--------|-------------------|
| **_speed_hz** | 50-8000Hz | Control loop frequency | 400Hz (default), 1000Hz (racing), 4000Hz+ (high-performance) |
| **_dt_s** | 0.000125-0.02s | Control loop timing | 1/_speed_hz (automatically calculated) |
| **Motor response time** | <2.5ms | End-to-end latency | Hardware dependent |

### Optimizing Control Loop Performance

#### 1. Update Rate Selection

```cpp
// Source: AP_MotorsMatrix::set_update_rate()
void set_update_rate(uint16_t speed_hz);
```

**Performance Impact Analysis:**
- **400Hz (2.5ms)**: Standard performance, suitable for most applications
- **1000Hz (1ms)**: Enhanced response for racing and aerobatic flight
- **2000Hz+ (0.5ms)**: High-performance applications requiring minimal latency
- **8000Hz (0.125ms)**: Maximum performance on capable hardware

**Hardware Limitations:**
- STM32F4 processors: Reliable up to 2kHz
- STM32H7 processors: Capable of 4-8kHz depending on system load
- ARM Cortex-M7: Full 8kHz capability with optimized firmware

#### 2. Control Loop Timing Optimization

The main control mixing algorithm processes thrust commands through several stages:

```cpp
// Performance-critical path (from AP_MotorsMatrix.cpp)
1. Input validation and limiting (lines 237-244)
2. Motor mixing calculations (lines 280-298) 
3. Thrust balancing and scaling (lines 359-406)
4. Motor output conversion (lines 171-183)
```

**Optimization Strategies:**
- Minimize CPU interrupts during control loop execution
- Use DMA for high-frequency sensor data
- Optimize thrust curve calculations for specific hardware
- Pre-calculate motor mixing matrices where possible

## PWM Update Rate Configuration

### PWM Protocol Performance Characteristics

| Protocol | Update Rate | Resolution | Latency | CPU Load |
|----------|-------------|------------|---------|----------|
| **Normal PWM** | 50-490Hz | 1μs | ~2ms | Low |
| **OneShot** | 1-2kHz | 1μs | ~1ms | Low |
| **OneShot125** | 1-8kHz | 0.125μs | ~0.5ms | Medium |
| **DShot150** | Up to 600Hz | Digital | ~1.5ms | Medium |
| **DShot300** | Up to 1.2kHz | Digital | ~0.8ms | Medium |
| **DShot600** | Up to 2.4kHz | Digital | ~0.4ms | High |
| **DShot1200** | Up to 4.8kHz | Digital | ~0.2ms | High |

### Protocol Selection Guidelines

#### Standard Performance Applications
```cpp
// Configuration for general multirotor flight
_pwm_type = PWMType::NORMAL;     // 490Hz default
_speed_hz = 490;                 // Matches ESC capabilities
```

#### High-Performance Racing Configuration
```cpp
// Optimized for minimal latency
_pwm_type = PWMType::DSHOT600;   // Digital protocol
_speed_hz = 2000;                // 2kHz update rate
```

#### Maximum Performance Setup
```cpp
// For capable hardware and ESCs
_pwm_type = PWMType::DSHOT1200;  // Highest performance
_speed_hz = 4000;                // Limited by ESC capability
```

### Update Rate Implementation

The `rc_set_freq()` function configures PWM output frequencies:

```cpp
// Source: AP_Motors_Class.cpp lines 128-200
void AP_Motors::rc_set_freq(uint32_t motor_mask, uint16_t freq_hz)
{
    if (freq_hz > 50) {
        _motor_fast_mask |= motor_mask;  // Enable fast PWM
    }
    
    const uint32_t mask = motor_mask_to_srv_channel_mask(motor_mask);
    hal.rcout->set_freq(mask, freq_hz);
    
    // Configure protocol-specific settings
    switch (_pwm_type) {
        case PWMType::DSHOT600:
            hal.rcout->set_output_mode(mask, AP_HAL::RCOutput::MODE_PWM_DSHOT600);
            break;
        // Additional protocol configurations...
    }
}
```

## ESC Protocol Selection

### Performance Comparison

#### Analog Protocols (PWM, OneShot)
**Advantages:**
- Universal ESC compatibility
- Lower CPU overhead
- Proven reliability
- Simple troubleshooting

**Disadvantages:**
- Higher latency (1-2ms)
- No telemetry feedback
- Susceptible to electrical noise
- Limited resolution

#### Digital Protocols (DShot)
**Advantages:**
- Sub-millisecond latency
- Built-in telemetry capability
- Error detection and correction
- Immune to electrical interference
- Precise throttle resolution

**Disadvantages:**
- Requires compatible ESCs
- Higher CPU processing load
- More complex troubleshooting
- Protocol-specific configuration required

### Protocol Selection Decision Matrix

| Application | Recommended Protocol | Update Rate | Justification |
|-------------|---------------------|-------------|---------------|
| **General Flying** | OneShot125 | 1kHz | Good balance of performance and compatibility |
| **Precision Hover** | Normal PWM | 490Hz | Stable, predictable response |
| **Aerobatic Flight** | DShot300 | 1.5kHz | Enhanced response with telemetry |
| **Racing/Competition** | DShot600 | 2-4kHz | Maximum performance and precision |
| **Large Multirotor** | Normal PWM | 200-400Hz | Reduces EMI and power consumption |

## Thrust Linearization Tuning

### Thrust Curve Mathematics

The thrust linearization system transforms pilot/autopilot thrust commands into motor actuator outputs using a configurable exponential curve:

```cpp
// Source: AP_Motors_Thrust_Linearization.cpp lines 116-130
float Thrust_Linearization::apply_thrust_curve_and_volt_scaling(float thrust) const
{
    float battery_scale = 1.0 / batt_voltage_filt.get();
    float thrust_curve_expo = constrain_float(curve_expo, -1.0, 1.0);
    
    if (is_zero(thrust_curve_expo)) {
        return lift_max * thrust * battery_scale;  // Linear response
    }
    
    // Exponential curve calculation for non-linear response
    float throttle_ratio = ((thrust_curve_expo - 1.0) + 
        safe_sqrt((1.0 - thrust_curve_expo) * (1.0 - thrust_curve_expo) + 
        4.0 * thrust_curve_expo * lift_max * thrust)) / (2.0 * thrust_curve_expo);
    
    return constrain_float(throttle_ratio * battery_scale, 0.0, 1.0);
}
```

### Key Tuning Parameters

#### MOT_THST_EXPO (Thrust Curve Exponent)
- **Range**: -1.0 to 1.0
- **Default**: 0.65 (multirotor), 0.0 (helicopter)
- **Effect**: Controls thrust curve linearity

**Tuning Guidelines:**
- **0.0**: Linear thrust response (best for precision hover)
- **0.5**: Moderate exponential curve (balanced response)
- **0.65**: Default exponential (good for manual flight)
- **1.0**: Maximum exponential curve (very responsive at low throttle)

#### MOT_SPIN_MIN (Motor Spin Minimum)
- **Range**: 0.0 to 1.0
- **Default**: 0.15
- **Function**: Minimum motor output when armed

**Performance Impact:**
- **Too Low (<0.10)**: Poor motor response, potential stalls
- **Optimal (0.15-0.20)**: Good response with safety margin
- **Too High (>0.25)**: Reduced thrust range, higher power consumption

#### MOT_SPIN_MAX (Motor Spin Maximum)
- **Range**: 0.0 to 1.0  
- **Default**: 0.95
- **Function**: Maximum motor output before saturation

**Optimization Strategy:**
- **Conservative (0.90)**: Maximum safety margin
- **Standard (0.95)**: Good balance of power and protection
- **Aggressive (0.98)**: Maximum thrust utilization

### Battery Voltage Compensation

The system automatically compensates for battery voltage drop:

```cpp
// Voltage compensation implementation
MOT_BAT_V_MAX = 4.2 * cell_count;  // Maximum voltage per cell
MOT_BAT_V_MIN = 3.3 * cell_count;  // Minimum voltage per cell
```

**Configuration Examples:**
- **4S Battery**: MAX=16.8V, MIN=13.2V
- **6S Battery**: MAX=25.2V, MIN=19.8V
- **12S Battery**: MAX=50.4V, MIN=39.6V

## Hardware-Specific Optimization

### Flight Controller Performance Classes

#### Class 1: Basic Controllers (STM32F4)
- **Maximum Update Rate**: 1-2kHz reliably
- **Recommended Protocols**: Normal PWM, OneShot
- **Motor Count Limit**: 8 motors for high-rate operation
- **CPU Load Threshold**: <80% for stable operation

#### Class 2: High-Performance Controllers (STM32H7)
- **Maximum Update Rate**: 4-8kHz
- **Recommended Protocols**: DShot300-600
- **Motor Count Limit**: 16+ motors at high rates  
- **CPU Load Threshold**: <70% for sustained operation

#### Class 3: Maximum Performance (ARM Cortex-M7)
- **Maximum Update Rate**: 8kHz sustained
- **Recommended Protocols**: DShot600-1200
- **Motor Count Limit**: 32 motors supported
- **CPU Load Threshold**: <60% for optimal performance

### ESC Performance Characteristics

#### Standard ESCs
- **Maximum Update Rate**: 490Hz (Normal PWM)
- **Latency**: 2-4ms response time
- **Compatibility**: Universal
- **Cost**: Low

#### High-Performance ESCs  
- **Maximum Update Rate**: 2-4kHz (DShot)
- **Latency**: 0.5-1ms response time
- **Features**: Telemetry, configuration
- **Cost**: Medium-High

#### Racing ESCs
- **Maximum Update Rate**: 8kHz+ (DShot1200)
- **Latency**: <0.5ms response time
- **Features**: Advanced timing, high current
- **Cost**: High

### Motor Count Scaling

Performance impact by motor configuration:

| Motor Count | CPU Load Factor | Memory Usage | Max Update Rate |
|-------------|-----------------|--------------|-----------------|
| 4 (Quad) | 1.0x | Base | 8kHz |
| 6 (Hexa) | 1.5x | +20% | 6kHz |
| 8 (Octo) | 2.0x | +40% | 4kHz |
| 12 (Dodeca) | 3.0x | +80% | 2kHz |
| 16+ (Large) | 4.0x+ | +120%+ | 1kHz |

## Performance Monitoring

### Key Performance Indicators

#### Control Loop Performance
```cpp
// Monitor main loop timing (internal metrics)
float loop_time_ms = _dt_s * 1000.0f;      // Target: 1/_speed_hz
float cpu_load_pct = scheduler.get_loop_rate_hz() / _speed_hz * 100.0f;
```

#### Motor Output Metrics
```cpp
// Track motor output characteristics  
float max_motor_output = 0.0f;
float min_motor_output = 1.0f;
float motor_imbalance = max_output - min_output;  // Target: <0.2
```

#### System Health Indicators
- **Loop timing consistency**: Jitter should be <5% of loop period
- **Motor saturation frequency**: Should be <10% of flight time
- **CPU load average**: Sustained load should be <70%
- **Memory utilization**: Available heap should remain >20%

### Performance Telemetry

ArduPilot provides real-time performance monitoring through MAVLink telemetry:

```cpp
// Key telemetry messages for motor performance
ATTITUDE:          // Control loop timing and attitude rates
SYS_STATUS:        // CPU load and system health  
SERVO_OUTPUT_RAW:  // Motor output values and saturation
POWER_STATUS:      // Battery voltage and current
```

### Diagnostic Tools

#### Ground Control Station Monitoring
- **Real-time plots**: Monitor motor outputs and timing
- **Performance graphs**: Track CPU load and loop timing
- **Motor test functions**: Verify individual motor response
- **Parameter tuning**: Live adjustment of performance parameters

#### Log Analysis
```cpp
// Critical log messages for performance analysis
RATE: Attitude control performance
CTUN: Throttle and altitude control  
MOT:  Motor output and mixing
PM:   Performance monitoring data
```

## Troubleshooting Guide

### Common Performance Issues

#### High Control Loop Latency

**Symptoms:**
- Sluggish response to control inputs
- Poor stability in gusty conditions
- High frequency oscillations

**Diagnosis:**
```cpp
// Check main loop timing
if (_dt_s > (1.0f / _speed_hz) * 1.1f) {
    // Loop timing is slow - investigate causes
}
```

**Solutions:**
1. **Reduce update rate**: Lower _speed_hz to sustainable level
2. **Optimize CPU load**: Disable unnecessary features
3. **Hardware upgrade**: Use faster flight controller
4. **Protocol optimization**: Switch to more efficient ESC protocol

#### Motor Output Saturation

**Symptoms:**
- Limited control authority
- Unexpected attitude changes
- Poor altitude hold performance

**Diagnosis:**
```cpp
// Monitor motor output range
for (uint8_t i = 0; i < motor_count; i++) {
    if (_actuator[i] >= 0.95f || _actuator[i] <= 0.05f) {
        // Motor saturation detected
    }
}
```

**Solutions:**
1. **Increase MOT_SPIN_MAX**: Allow higher motor outputs
2. **Reduce control gains**: Lower attitude controller aggressiveness
3. **Motor upgrade**: Use higher thrust-to-weight ratio
4. **Weight reduction**: Improve vehicle power-to-weight ratio

#### Uneven Motor Performance

**Symptoms:**
- Constant attitude drift
- High motor imbalance
- Excessive battery consumption

**Diagnosis:**
```cpp
// Check motor balance (from check_for_failed_motor)
float thrust_balance = rpyt_high * number_motors / rpyt_sum;
if (thrust_balance >= 1.5f) {
    // Significant motor imbalance detected
}
```

**Solutions:**
1. **Motor calibration**: Ensure all ESCs are properly calibrated
2. **Hardware inspection**: Check for damaged propellers or motors
3. **Frame alignment**: Verify structural integrity and alignment
4. **ESC firmware**: Update to latest compatible firmware

#### ESC Protocol Issues

**Symptoms:**
- Intermittent motor response
- Digital protocol errors
- Communication timeouts

**Diagnosis:**
- Check ESC compatibility with selected protocol
- Monitor for DShot error counts
- Verify electrical connections and power supply

**Solutions:**
1. **Protocol downgrade**: Use more compatible protocol (DShot → OneShot → PWM)
2. **Update rate reduction**: Lower frequency to ESC capabilities
3. **ESC firmware update**: Ensure latest compatible firmware
4. **Electrical optimization**: Improve power supply and wiring

### Performance Debugging Workflow

#### Step 1: Baseline Measurement
1. Record current performance metrics
2. Document existing configuration
3. Establish performance goals
4. Identify limiting factors

#### Step 2: Systematic Optimization
1. **Hardware verification**: Confirm all components are functioning
2. **Protocol selection**: Choose optimal ESC protocol
3. **Update rate tuning**: Find maximum sustainable frequency
4. **Parameter optimization**: Tune thrust curves and limits

#### Step 3: Validation and Testing
1. **Bench testing**: Verify motor response and timing
2. **Flight testing**: Confirm improved performance
3. **Load testing**: Verify stability under various conditions
4. **Performance monitoring**: Continuously track key metrics

### Emergency Procedures

#### Performance Degradation Response

**Immediate Actions:**
1. **Reduce update rate**: Lower to known stable configuration
2. **Simplify protocol**: Switch to basic PWM if needed
3. **Reset parameters**: Return to default values if unstable
4. **Monitor telemetry**: Watch for further degradation

**Long-term Solutions:**
1. **Hardware analysis**: Identify root cause of degradation
2. **Incremental tuning**: Gradually re-optimize performance
3. **Documentation**: Record lessons learned and optimal settings
4. **Preventive measures**: Implement monitoring to prevent recurrence

### Advanced Optimization Techniques

#### Custom Motor Mixing

For specialized vehicle configurations, motor mixing can be optimized:

```cpp
// Example: Custom motor factors for asymmetric frame
void add_motor_raw(int8_t motor_num, float roll_fac, float pitch_fac, 
                   float yaw_fac, uint8_t testing_order, float throttle_factor)
```

#### Dynamic Performance Scaling

Implement adaptive performance based on flight conditions:

```cpp
// Pseudo-code for dynamic optimization
if (high_wind_conditions) {
    increase_update_rate();  // Better disturbance rejection
} else if (precision_hover) {
    optimize_for_smoothness();  // Reduce noise and vibration
}
```

#### Thermal Management

High-performance operations generate heat that affects performance:

1. **Monitor component temperatures**
2. **Implement thermal throttling if needed**
3. **Optimize cooling for continuous operation**
4. **Consider duty cycle limitations**

## Conclusion

The AP_Motors performance tuning system provides extensive configurability for optimizing multirotor performance across diverse applications. Success requires understanding the interaction between hardware capabilities, software configuration, and operational requirements.

**Key Success Factors:**
- Match configuration to hardware capabilities
- Optimize incrementally and test thoroughly  
- Monitor performance continuously
- Document successful configurations for reproducibility

**Remember**: Always prioritize flight safety over maximum performance. Aggressive tuning should only be performed by experienced operators with appropriate safety measures in place.

For additional support and advanced configurations, consult the ArduPilot community forums and technical documentation.

## References

- **Source Code Analysis**: 
  - `libraries/AP_Motors/AP_MotorsMatrix.cpp` - Core motor mixing implementation
  - `libraries/AP_Motors/AP_Motors_Class.cpp` - Base motor control functionality  
  - `libraries/AP_Motors/AP_Motors_Thrust_Linearization.cpp` - Thrust curve processing
  - `libraries/AP_Motors/AP_Motors_Class.h` - Motor control interface definitions

- **ArduPilot Documentation**: 
  - Parameter reference for MOT_* parameters
  - Hardware compatibility matrices
  - ESC protocol specifications

- **Community Resources**:
  - ArduPilot Discourse forum performance tuning discussions
  - Parameter tuning guides for specific vehicle types
  - Hardware-specific optimization guides

---

*This documentation is based on ArduPilot source code analysis and represents current implementation as of the latest firmware release. Always verify parameter ranges and compatibility with your specific hardware configuration.*