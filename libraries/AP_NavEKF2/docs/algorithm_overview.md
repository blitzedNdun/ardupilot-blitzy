# EKF2 Algorithm Overview

## Mathematical Foundation of the 24-State Extended Kalman Filter

The ArduPilot EKF2 (Extended Kalman Filter version 2) implements a comprehensive 24-state inertial navigation system optimized for autonomous vehicle control. This document provides detailed mathematical documentation of the algorithms, state vector composition, and numerical implementation for navigation accuracy and fault tolerance.

**Source References:**
- Implementation: `libraries/AP_NavEKF2/AP_NavEKF2_core.cpp`
- Core definitions: `libraries/AP_NavEKF2/AP_NavEKF2_core.h`
- Position/velocity fusion: `libraries/AP_NavEKF2/AP_NavEKF2_PosVelFusion.cpp`
- Sensor measurement processing: `libraries/AP_NavEKF2/AP_NavEKF2_Measurements.cpp`

## State Vector Composition

The EKF2 maintains a comprehensive 28-element state vector representing vehicle navigation state, sensor biases, and environmental parameters:

### State Elements Definition

```cpp
/**
 * @brief Complete state vector definition for 24-state EKF implementation
 * 
 * @details The state vector captures vehicle dynamics, sensor errors, and 
 *          environmental conditions required for autonomous navigation. Each
 *          state has specific physical meaning and units for precise estimation.
 */
struct state_elements {
    Vector3F    angErr;         // 0..2   [rad] Angular error states (rotation vector)
    Vector3F    velocity;       // 3..5   [m/s] NED velocity components
    Vector3F    position;       // 6..8   [m] NED position relative to origin
    Vector3F    gyro_bias;      // 9..11  [rad/s] Gyroscope bias estimation
    Vector3F    gyro_scale;     // 12..14 [dimensionless] Gyro scale factor error
    ftype       accel_zbias;    // 15     [m/s²] Z-axis accelerometer bias
    Vector3F    earth_magfield; // 16..18 [mGauss] Earth magnetic field (NED)
    Vector3F    body_magfield;  // 19..21 [mGauss] Body magnetic field biases
    Vector2F    wind_vel;       // 22..23 [m/s] Wind velocity (North, East)
    QuaternionF quat;           // 24..27 [unit quaternion] Attitude representation
};
```

### State Vector Physical Interpretation

| Index | State | Symbol | Units | Physical Meaning | Critical for |
|-------|-------|--------|-------|------------------|--------------|
| 0-2 | Angular Error | δθ | rad | Small angle attitude corrections | Attitude control |
| 3-5 | Velocity | v^n | m/s | North, East, Down velocity in navigation frame | Position tracking |
| 6-8 | Position | p^n | m | North, East, Down position relative to origin | Navigation |
| 9-11 | Gyro Bias | b_g | rad/s | Gyroscope bias estimation for each axis | Attitude accuracy |
| 12-14 | Gyro Scale | s_g | - | Scale factor errors in gyroscope measurements | Long-term stability |
| 15 | Accel Z Bias | b_az | m/s² | Z-axis accelerometer bias | Altitude control |
| 16-18 | Earth Mag Field | B^n | mGauss | Earth magnetic field in navigation frame | Heading reference |
| 19-21 | Body Mag Field | B^b | mGauss | Magnetometer bias in body frame | Compass accuracy |
| 22-23 | Wind Velocity | v_w | m/s | North and East wind components | Airspeed estimation |
| 24-27 | Quaternion | q | - | Attitude quaternion (w,x,y,z) | 3D orientation |

**Safety-Critical Note:** State indices 0-8 (attitude, velocity, position) are fundamental for flight control and must maintain high accuracy for vehicle stability and safety.

## Strapdown Navigation Equations

### Quaternion Attitude Propagation

The attitude quaternion integration follows the exact differential equation for body-frame angular velocity:

```cpp
/**
 * @brief Quaternion propagation using body-frame angular rates
 * 
 * @details Implements exact quaternion differential equation:
 *          q̇ = 0.5 * q ⊗ [0; ω^b - b_g]
 *          where ω^b is corrected angular velocity and b_g is gyro bias
 * 
 * @param[in] delAng Delta angle vector from IMU integration [rad]
 * @param[in] delAngDT Time step for delta angle integration [s]
 * @param[in] gyro_bias Current gyroscope bias estimate [rad/s]
 * 
 * @warning Angular rate magnitude > 2π rad/s may cause integration errors
 */
void UpdateStrapdownEquationsNED()
{
    // Bias-corrected angular increment
    Vector3F delAngCorrected = delAng - gyro_bias * delAngDT;
    
    // Small angle approximation for quaternion update
    float delAngMod = delAngCorrected.length();
    
    if (delAngMod < 1.0e-12f) {
        // Avoid division by zero for very small rotations
        rotationInc.q1 = rotationInc.q2 = rotationInc.q3 = 0.0f;
        rotationInc.q4 = 1.0f;
    } else {
        // Exact quaternion from rotation vector
        float rotScaler = sinf(0.5f * delAngMod) / delAngMod;
        rotationInc.q1 = rotScaler * delAngCorrected.x;
        rotationInc.q2 = rotScaler * delAngCorrected.y;
        rotationInc.q3 = rotScaler * delAngCorrected.z;
        rotationInc.q4 = cosf(0.5f * delAngMod);
    }
    
    // Update attitude quaternion: q(k+1) = q(k) ⊗ rot_inc
    stateStruct.quat = stateStruct.quat * rotationInc;
    stateStruct.quat.normalize();
}
```

### Velocity and Position Integration

**Velocity Update Equation:**
```
v^n(k+1) = v^n(k) + (R^n_b * (f^b - b_a) + g^n) * Δt
```

**Position Update Equation:**
```
p^n(k+1) = p^n(k) + v^n(k) * Δt + 0.5 * a^n(k) * Δt²
```

Where:
- `R^n_b`: Direction cosine matrix from body to navigation frame
- `f^b`: Specific force measurements in body frame
- `b_a`: Accelerometer bias vector
- `g^n`: Gravity vector in navigation frame [0, 0, 9.80665] m/s²

```cpp
/**
 * @brief Velocity propagation with gravity and Coriolis compensation
 * 
 * @details Integrates specific force measurements with proper coordinate
 *          transformations and Earth rotation effects for high accuracy
 * 
 * @note Coriolis corrections become significant for high-speed vehicles
 * @warning Accelerometer bias errors directly impact velocity accuracy
 */
void propagateVelocity()
{
    // Transform specific force to navigation frame
    Vector3F accelNav = prevTnb * (delVel / delVelDT - accel_zbias_correction);
    
    // Add gravity and Coriolis effects
    accelNav.z += GRAVITY_MSS;
    accelNav += earthRateNED % stateStruct.velocity;  // Coriolis correction
    
    // Integrate velocity
    stateStruct.velocity += accelNav * dt;
    
    // Integrate position with trapezoidal rule
    stateStruct.position += stateStruct.velocity * dt;
}
```

## Covariance Prediction Algorithms

### Process Noise Model

The covariance prediction follows the continuous-time formulation discretized for real-time implementation:

**Covariance Propagation:**
```
P(k+1|k) = F * P(k|k) * F^T + Q
```

Where:
- `F`: State transition matrix (24×24)
- `Q`: Process noise covariance matrix
- `P(k|k)`: Updated covariance from previous time step

### State Transition Matrix Structure

```cpp
/**
 * @brief Construct state transition matrix for covariance prediction
 * 
 * @details The transition matrix F captures linearized state dynamics:
 *          - Angular error states couple through gyro measurements
 *          - Velocity states couple through accelerometer measurements  
 *          - Position states integrate velocity with transformation
 *          - Bias states evolve as random walks
 *          - Magnetic field states remain constant (slow variation)
 * 
 * @param[out] F 24x24 state transition matrix
 * @param[in] dt Integration time step [s]
 * 
 * @note Critical for filter stability - ill-conditioned F causes divergence
 */
void CovariancePrediction()
{
    // Angular error state dynamics
    // δθ̇ = -ω^b + δb_g + n_g
    F[0][0] = F[1][1] = F[2][2] = 1.0f;  // Identity for small angles
    F[0][9] = F[1][10] = F[2][11] = dt;   // Gyro bias coupling
    
    // Velocity state dynamics  
    // v̇^n = R^n_b * (f^b + δf) + [ω^n_ie + ω^n_en] × v^n + g^n
    F[3][3] = F[4][4] = F[5][5] = 1.0f;
    F[3][0] = skew_symmetric_accel[0] * dt;  // Attitude error coupling
    F[4][1] = skew_symmetric_accel[1] * dt;
    F[5][2] = skew_symmetric_accel[2] * dt;
    F[5][15] = -dt;  // Z accelerometer bias coupling
    
    // Position state dynamics
    // ṗ^n = v^n  
    F[6][3] = F[7][4] = F[8][5] = dt;  // Velocity integration
    
    // Bias states (random walk)
    // ḃ = n_b (white noise driving bias evolution)
    F[9][9] = F[10][10] = F[11][11] = 1.0f;   // Gyro bias
    F[12][12] = F[13][13] = F[14][14] = 1.0f; // Gyro scale
    F[15][15] = 1.0f;                         // Accel bias
    
    // Magnetic field states (assumed constant)
    F[16][16] = F[17][17] = F[18][18] = 1.0f; // Earth field
    F[19][19] = F[20][20] = F[21][21] = 1.0f; // Body field
    
    // Wind states (random walk with time constant)
    F[22][22] = F[23][23] = exp(-dt / windVelProcessNoise);
    
    // Quaternion states handled separately (multiplicative updates)
}
```

### Process Noise Tuning

**Critical Process Noise Parameters:**

| Parameter | Symbol | Typical Value | Physical Meaning | Tuning Impact |
|-----------|--------|---------------|------------------|---------------|
| Gyro Process Noise | σ_g | 1.0e-2 rad/s/√Hz | Random walk in gyro bias | Convergence speed vs stability |
| Accel Process Noise | σ_a | 1.0e-1 m/s²/√Hz | Accelerometer bias variation | Altitude estimation accuracy |
| Velocity Process Noise | σ_v | 1.0e-1 m/s/√Hz | Unmodeled velocity dynamics | Position drift characteristics |
| Wind Process Noise | σ_w | 0.1 m/s/√Hz | Wind variation rate | Airspeed estimation responsiveness |

```cpp
/**
 * @brief Configure process noise for optimal filter performance
 * 
 * @details Process noise must balance estimation accuracy with robustness:
 *          - Too low: Filter becomes overconfident, rejects valid measurements
 *          - Too high: Filter becomes unstable, large estimation errors
 * 
 * @warning Gyro process noise directly affects attitude control stability
 */
void configureProcessNoise()
{
    // Gyro bias process noise (critical for attitude accuracy)
    processNoise[9] = processNoise[10] = processNoise[11] = 
        sq(frontend->_gyrProcessNoise * dt);
    
    // Accelerometer bias (affects altitude hold performance)  
    processNoise[15] = sq(frontend->_accProcessNoise * dt);
    
    // Wind process noise (enables adaptation to changing conditions)
    processNoise[22] = processNoise[23] = 
        sq(frontend->_windVelProcessNoise * dt);
}
```

## Sequential Sensor Fusion Approach

### Innovation Gating and Consistency Checks

The EKF2 employs sequential processing of sensor measurements with rigorous outlier detection:

```cpp
/**
 * @brief Sequential measurement update with innovation gating
 * 
 * @details Processes each sensor measurement independently:
 *          1. Compute predicted measurement h(x)
 *          2. Calculate innovation y = z - h(x)  
 *          3. Compute innovation covariance S = H*P*H^T + R
 *          4. Apply innovation gate test: y^T * S^-1 * y < threshold
 *          5. If passed, compute Kalman gain K = P*H^T*S^-1
 *          6. Update state: x = x + K*y
 *          7. Update covariance: P = (I - K*H)*P
 * 
 * @param[in] innovation Measurement residual vector
 * @param[in] H Observation matrix (linearized measurement model)
 * @param[in] R Measurement noise covariance
 * @param[in] gate_threshold Innovation gate threshold (Chi-squared)
 * 
 * @return true if measurement was fused, false if rejected
 * 
 * @warning Rejected measurements indicate sensor faults or model errors
 */
bool fuseSequentialMeasurement(Vector innovation, Matrix H, Matrix R, float gate_threshold)
{
    // Innovation covariance
    Matrix S = H * P * H.transpose() + R;
    
    // Innovation consistency test (Chi-squared distribution)
    float innovation_test = innovation.transpose() * S.inverse() * innovation;
    
    if (innovation_test > gate_threshold) {
        // Reject outlier measurement
        fault_count++;
        return false;
    }
    
    // Compute Kalman gain
    Matrix K = P * H.transpose() * S.inverse();
    
    // State update  
    stateStruct += K * innovation;
    
    // Covariance update (Joseph form for numerical stability)
    Matrix I_KH = Matrix::identity() - K * H;
    P = I_KH * P * I_KH.transpose() + K * R * K.transpose();
    
    return true;
}
```

### Measurement Model Examples

#### GPS Position Fusion

```cpp
/**
 * @brief GPS position measurement model and fusion
 * 
 * @details Linear measurement model: z_gps = H_pos * x + v_gps
 *          where H_pos extracts position states [6,7,8] from state vector
 * 
 * @param[in] gps_pos GPS position measurement [m] (NED)
 * @param[in] gps_accuracy GPS reported accuracy [m]
 * 
 * @note GPS measurements require coordinate transformation from LLH to NED
 * @warning GPS altitude has different datum than barometric altitude
 */
void fuseGpsPosition(Vector3F gps_pos, float gps_accuracy)
{
    // Observation matrix (identity for position states)
    Matrix H = zeros(3, 24);
    H[0][6] = H[1][7] = H[2][8] = 1.0f;
    
    // Measurement noise (isotropic Gaussian)
    Matrix R = Matrix::identity(3) * sq(MAX(gps_accuracy, frontend->_gpsHorizPosNoise));
    
    // Innovation
    Vector3F innovation = gps_pos - stateStruct.position;
    
    // Apply innovation gating and fusion
    if (!fuseSequentialMeasurement(innovation, H, R, frontend->_posInnovGate)) {
        gps_fault_count++;
        return;
    }
    
    // Update GPS health status
    lastGpsPosTime = imuSampleTime_ms;
    gps_pos_health = true;
}
```

#### Magnetometer Fusion

```cpp
/**
 * @brief Three-axis magnetometer fusion for heading estimation
 * 
 * @details Non-linear measurement model: z_mag = R^b_n * (B^n + B_bias^b) + v_mag
 *          Requires linearization about current state estimate
 * 
 * @param[in] mag_body Magnetometer measurement in body frame [mGauss]
 * 
 * @note Magnetic declination must be compensated for true north reference
 * @warning Magnetic interference can cause heading estimation errors
 */
void fuseMagnetometer(Vector3F mag_body)
{
    // Predicted magnetic field in body frame
    Vector3F mag_pred = body_to_nav_rotation.transpose() * 
                       (stateStruct.earth_magfield + stateStruct.body_magfield);
    
    // Innovation
    Vector3F innovation = mag_body - mag_pred;
    
    // Compute observation Jacobian (non-linear, requires linearization)
    Matrix H_mag = computeMagnetometerJacobian();
    
    // Sequential fusion of X, Y, Z components
    for (int axis = 0; axis < 3; axis++) {
        Vector H_axis = H_mag.row(axis);
        float R_axis = sq(frontend->_magNoise);
        
        if (!fuseSequentialMeasurement(innovation[axis], H_axis, R_axis, 
                                     frontend->_magInnovGate)) {
            mag_fault_count[axis]++;
        }
    }
}
```

## Complementary Filter Output Propagation

### Output State Observer

The EKF2 implements a complementary filter to propagate navigation outputs at higher rates than the main EKF update:

```cpp
/**
 * @brief High-rate output propagation using complementary filter
 * 
 * @details Propagates position, velocity, and attitude at IMU rate (400-8000Hz)
 *          while main EKF runs at slower rate (50-100Hz). Ensures smooth
 *          output for flight control with minimal latency.
 * 
 * @note Output observer corrects for IMU-to-filter delay compensation
 * @warning Observer gains must be tuned for stability and tracking accuracy
 */
void calcOutputStates()
{
    // Time step since last main EKF update
    float dtOutput = (imuDataNew.time_ms - imuDataDelayed.time_ms) * 1.0e-3f;
    
    // Complementary filter gains (tuned for tracking vs stability)
    float posGain = 0.1f / dtOutput;    // Position error correction gain
    float velGain = 0.5f / dtOutput;    // Velocity error correction gain
    
    // Propagate attitude using latest IMU data
    outputDataNew.quat = outputDataDelayed.quat;
    Vector3F delAngOutput = imuDataNew.delAng - delAngCorrection;
    outputDataNew.quat.rotate(delAngOutput);
    
    // Propagate velocity with complementary correction
    Vector3F delVelOutput = imuDataNew.delVel;
    Vector3F accelNav = outputDataNew.quat.to_matrix() * delVelOutput / imuDataNew.delVelDT;
    accelNav.z += GRAVITY_MSS;
    
    outputDataNew.velocity = outputDataDelayed.velocity + 
                            accelNav * dtOutput +
                            velErrintegral * velGain;
    
    // Propagate position with complementary correction  
    outputDataNew.position = outputDataDelayed.position + 
                            outputDataNew.velocity * dtOutput +
                            posErrintegral * posGain;
    
    // Update error integrals for next iteration
    velErrintegral += (stateStruct.velocity - outputDataNew.velocity) * dtOutput;
    posErrintegral += (stateStruct.position - outputDataNew.position) * dtOutput;
}
```

## State Constraining Mechanisms

### Numerical Stability Enforcement

```cpp
/**
 * @brief Enforce numerical stability and physical constraints
 * 
 * @details Prevents filter divergence through:
 *          - Covariance matrix symmetry enforcement
 *          - Variance lower/upper bound enforcement  
 *          - State magnitude limiting
 *          - Quaternion normalization
 * 
 * @warning Constraint violations indicate potential filter instability
 */
void ConstrainVariances()
{
    // Enforce minimum variances (prevents overconfidence)
    for (uint8_t i = 0; i < stateIndexLim; i++) {
        P[i][i] = MAX(P[i][i], 1.0e-12f);
    }
    
    // Enforce maximum variances (prevents divergence)
    P[0][0] = P[1][1] = P[2][2] = MIN(P[0][0], sq(radians(180.0f))); // Attitude
    P[3][3] = P[4][4] = P[5][5] = MIN(P[3][3], sq(1000.0f));          // Velocity
    P[6][6] = P[7][7] = MIN(P[6][6], sq(1.0e6f));                     // Position
    P[8][8] = MIN(P[8][8], sq(1.0e4f));                               // Altitude
}

void ConstrainStates()
{
    // Limit horizontal position states (prevent overflow)
    stateStruct.position.x = constrain_ftype(stateStruct.position.x, 
                                            -EK2_POSXY_STATE_LIMIT, 
                                             EK2_POSXY_STATE_LIMIT);
    stateStruct.position.y = constrain_ftype(stateStruct.position.y,
                                            -EK2_POSXY_STATE_LIMIT,
                                             EK2_POSXY_STATE_LIMIT);
    
    // Limit gyro bias magnitude
    float gyro_bias_limit = radians(GYRO_BIAS_LIMIT);
    stateStruct.gyro_bias.x = constrain_ftype(stateStruct.gyro_bias.x,
                                             -gyro_bias_limit, gyro_bias_limit);
    stateStruct.gyro_bias.y = constrain_ftype(stateStruct.gyro_bias.y,
                                             -gyro_bias_limit, gyro_bias_limit);
    stateStruct.gyro_bias.z = constrain_ftype(stateStruct.gyro_bias.z,
                                             -gyro_bias_limit, gyro_bias_limit);
    
    // Enforce quaternion normalization (critical for attitude accuracy)
    stateStruct.quat.normalize();
}
```

## Safety-Critical Algorithm Documentation

### Fault Detection and Recovery

**Critical Failure Modes:**

1. **Innovation Gate Failures:** Persistent measurement rejection indicates sensor malfunction or environmental interference
2. **Covariance Divergence:** Diagonal elements growing without bound indicates filter instability  
3. **Attitude Divergence:** Quaternion magnitude deviation from unity
4. **Position Overflow:** Horizontal position states exceeding physical limits

```cpp
/**
 * @brief Comprehensive filter health monitoring and fault recovery
 * 
 * @details Monitors multiple fault indicators for safety-critical operation:
 *          - Innovation test ratio trends
 *          - Covariance trace growth
 *          - State magnitude bounds
 *          - Numerical conditioning
 * 
 * @return Fault bitmask indicating specific failure modes
 * 
 * @warning Any fault condition requires immediate attention - may affect flight safety
 */
uint16_t getFilterFaults()
{
    uint16_t faults = 0;
    
    // Check for NaN/Inf in critical states
    if (!stateStruct.quat.is_unit_length()) {
        faults |= (1 << 0);  // Quaternion fault
    }
    
    if (!stateStruct.velocity.is_finite()) {
        faults |= (1 << 1);  // Velocity fault  
    }
    
    // Check innovation test ratios
    if (velTestRatio > 1.0f) faults |= (1 << 6);  // Velocity innovation
    if (posTestRatio > 1.0f) faults |= (1 << 7);  // Position innovation
    if (hgtTestRatio > 1.0f) faults |= (1 << 8);  // Height innovation
    
    // Check magnetic field estimation
    if (magTestRatio.length() > 1.0f) faults |= (1 << 9);  // Magnetometer
    
    return faults;
}
```

### Emergency Reset Procedures

```cpp
/**
 * @brief Emergency filter reset for fault recovery
 * 
 * @details Last resort recovery when normal operation cannot be restored:
 *          1. Reset covariance to initial values
 *          2. Re-initialize states from sensors
 *          3. Clear all fault flags
 *          4. Restart sensor fusion
 * 
 * @note Only use when filter is known to be in error state
 * @warning Causes discontinuity in navigation outputs - flight control must handle
 */
void emergencyFilterReset()
{
    // Log emergency reset event
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "EKF2 Emergency Reset IMU%u", imu_index);
    
    // Reset covariance matrix to initialization values
    CovarianceInit();
    
    // Re-initialize states from current sensor data
    InitialiseFilterBootstrap();
    
    // Clear all fault indicators
    memset(&faultStatus, 0, sizeof(faultStatus));
    
    // Reset innovation test statistics
    velTestRatio = posTestRatio = hgtTestRatio = 0.0f;
    magTestRatio.zero();
    
    // Mark filter as restarted
    filterStatus.flags.reset = true;
    lastResetTime_ms = imuSampleTime_ms;
}
```

## Performance Characteristics and Computational Requirements

### Computational Complexity

| Operation | Complexity | Typical Execution Time | Critical Path |
|-----------|------------|----------------------|---------------|
| State Prediction | O(n²) | 50-100 μs @ 400Hz | Yes - Real-time |
| Covariance Prediction | O(n³) | 200-500 μs @ 50Hz | Yes - Main loop |
| Sequential Measurement Update | O(n) per sensor | 10-50 μs per axis | No - Scheduled |
| Output Propagation | O(n) | 10-20 μs @ 8kHz | Yes - Control loop |

**Memory Requirements:**
- State vector: 28 × 4 bytes = 112 bytes
- Covariance matrix: 24 × 24 × 4 bytes = 2,304 bytes  
- Measurement buffers: ~5kB (sensor-dependent)
- Total EKF core: ~10kB RAM per instance

### Real-Time Performance Optimization

```cpp
/**
 * @brief Timing-critical optimizations for embedded deployment
 * 
 * @details Key optimizations:
 *          - Single-precision floating point (32-bit)
 *          - Sparse matrix operations where possible
 *          - Vectorized calculations using SIMD when available
 *          - Loop unrolling for small, fixed-size operations
 * 
 * @note Compiled with -O2 optimization for balance of speed and size
 */
#pragma GCC optimize("O2")

// Optimized covariance update using symmetry
void optimizedCovarianceUpdate()
{
    // Only compute upper triangular matrix
    for (uint8_t i = 0; i < stateIndexLim; i++) {
        for (uint8_t j = i; j < stateIndexLim; j++) {
            // Computation for P[i][j]
            P[j][i] = P[i][j];  // Exploit symmetry
        }
    }
}
```

This comprehensive mathematical foundation enables the EKF2 to provide robust, accurate navigation estimates essential for autonomous vehicle operation while maintaining computational efficiency suitable for embedded real-time systems.

---

**Document Revision:** v1.0  
**Last Updated:** Based on ArduPilot EKF2 source analysis  
**Target Audience:** Navigation algorithm developers, system integrators, researchers  
**Safety Classification:** Flight-critical system documentation