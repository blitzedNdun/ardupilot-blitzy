# ArduPilot Inline Comment Guidelines

## Overview

This document establishes comprehensive standards for inline comments within ArduPilot source code to improve readability, maintainability, and developer onboarding. These guidelines are essential for a safety-critical system controlling over 1 million autonomous vehicles worldwide, where clear code understanding can prevent catastrophic failures.

## Table of Contents

- [1. Comment Density and Placement Standards](#1-comment-density-and-placement-standards)
- [2. Safety-Critical Code Comment Requirements](#2-safety-critical-code-comment-requirements)
- [3. Algorithm Explanation Standards](#3-algorithm-explanation-standards)
- [4. Variable and State Explanation Requirements](#4-variable-and-state-explanation-requirements)
- [5. Timing-Critical Code Comment Standards](#5-timing-critical-code-comment-standards)
- [6. TODO and FIXME Comment Standards](#6-todo-and-fixme-comment-standards)
- [7. Comment Formatting and Style](#7-comment-formatting-and-style)
- [8. Examples and Best Practices](#8-examples-and-best-practices)

## 1. Comment Density and Placement Standards

### 1.1 Function-Level Comments

**Every public function** must have a comprehensive header comment using the following format:

```cpp
/**
 * @brief Calculate desired attitude from pilot input and current state
 * 
 * @details This function implements rate-controlled stabilize mode,
 *          converting pilot stick inputs to desired attitude quaternions
 *          while respecting configured limits and expo curves.
 *          Called at main loop rate (typically 400Hz).
 * 
 * @param[in]  pilot_roll_cd   Pilot roll input in centidegrees (-4500 to 4500)
 * @param[in]  pilot_pitch_cd  Pilot pitch input in centidegrees (-4500 to 4500)
 * @param[in]  pilot_yaw_rate  Pilot yaw rate in deg/s
 * @param[out] target_attitude Desired vehicle attitude quaternion
 * 
 * @return true if calculation successful, false if limits exceeded
 * 
 * @note This is called at main loop rate (typically 400Hz)
 * @warning Modifying rate limits can affect vehicle stability
 */
bool calculate_attitude_target(int16_t pilot_roll_cd, int16_t pilot_pitch_cd, 
                              float pilot_yaw_rate, Quaternion &target_attitude);
```

### 1.2 Complex Logic Blocks

**Every block of complex logic** (>10 lines or containing mathematical operations) must have explanatory comments:

```cpp
// The attitude controller works around the concept of the desired attitude, target attitude
// and measured attitude. The desired attitude is the attitude input into the attitude controller
// that expresses where the higher level code would like the aircraft to move to. The target attitude is moved
// to the desired attitude with jerk, acceleration, and velocity limits. The target angular velocities are fed
// directly into the rate controllers. The angular error between the measured attitude and the target attitude is
// fed into the angle controller and the output of the angle controller summed at the input of the rate controllers.
// By feeding the target angular velocity directly into the rate controllers the measured and target attitudes
// remain very close together.
```

### 1.3 Comment Density Requirements

| Code Category | Minimum Comment Density | Comment Requirements |
|---------------|------------------------|---------------------|
| **Control Algorithms** | 1 comment per 5-8 lines | Mathematical formulas, control theory explanations |
| **State Machines** | 1 comment per state transition | State purpose, transition conditions |
| **Sensor Processing** | 1 comment per 3-5 lines | Calibration steps, error handling |
| **Safety Systems** | 1 comment per 2-3 lines | Failure modes, recovery actions |
| **Utility Functions** | 1 comment per 10-15 lines | Input validation, edge cases |

### 1.4 Strategic Comment Placement

Comments should be placed:
- **Before complex operations**: Explain what will happen next
- **After critical calculations**: Explain what was just computed
- **At loop boundaries**: Explain iteration purpose and termination conditions
- **Before state changes**: Explain why the state change is necessary

## 2. Safety-Critical Code Comment Requirements

### 2.1 Failsafe System Documentation

All failsafe mechanisms must include comprehensive failure mode analysis:

```cpp
/**
 * SAFETY-CRITICAL: Battery failsafe monitoring and response
 * 
 * FAILURE MODES:
 * - Voltage sensor failure: Switch to current-based estimation
 * - Complete power loss: Triggers emergency landing sequence
 * - Gradual voltage drop: Progressive failsafe stages (warn -> RTL -> land)
 * 
 * RECOVERY PROCEDURES:
 * 1. Warning stage (>10.5V): Display warning, reduce power consumption
 * 2. Critical stage (>10.0V): Force RTL mode, disable non-essential systems
 * 3. Emergency stage (<10.0V): Immediate emergency landing sequence
 * 
 * SAFETY MARGINS:
 * - Warning threshold: 2.0V above critical battery cutoff
 * - Critical threshold: 1.0V above minimum safe operation
 * - Emergency threshold: Prevents deep discharge damage
 */
void battery_failsafe_check()
{
    // Get filtered battery voltage (5-sample moving average for noise reduction)
    float voltage = battery.voltage_filtered();
    
    // Check for sensor failure (voltage reading outside physical limits)
    if (voltage < 5.0f || voltage > 30.0f) {
        // CRITICAL: Voltage sensor failed - switch to current-based estimation
        battery.set_failsafe_state(BATTERY_FAILSAFE_SENSOR_FAILED);
        voltage = battery.voltage_from_current_draw();
    }
    
    // Progressive failsafe stages with hysteresis to prevent oscillation
    if (voltage < BATTERY_VOLTAGE_EMERGENCY) {
        // EMERGENCY: Immediate landing required - vehicle may lose power any moment
        set_mode(Mode::Number::LAND, ModeReason::BATTERY_FAILSAFE_EMERGENCY);
    } else if (voltage < BATTERY_VOLTAGE_CRITICAL) {
        // CRITICAL: Return to launch - limited flight time remaining
        set_mode(Mode::Number::RTL, ModeReason::BATTERY_FAILSAFE_CRITICAL);
    } else if (voltage < BATTERY_VOLTAGE_WARNING) {
        // WARNING: Notify pilot - begin power conservation measures
        gcs().send_text(MAV_SEVERITY_WARNING, "Battery low: %.1fV", voltage);
        reduce_power_consumption();
    }
}
```

### 2.2 Critical Parameter Bounds

All safety-critical parameters must document their safe ranges and failure implications:

```cpp
// SAFETY-CRITICAL: Maximum angular velocity limits
// VALUES: Roll/Pitch: 0-720 deg/s (0 disables limit, >720 may cause instability)
//         Yaw: 0-360 deg/s (higher values may cause loss of heading control)
// FAILURE RISK: Values above limits can cause:
//   - Vehicle oscillation and loss of control
//   - Structural damage from excessive G-forces  
//   - Pilot disorientation in manual modes
// VALIDATION: Limits enforced by input_shaping_angle() function
float _ang_vel_roll_max_degs = 360.0f;  // Maximum roll rate (deg/s)
float _ang_vel_pitch_max_degs = 360.0f; // Maximum pitch rate (deg/s)
float _ang_vel_yaw_max_degs = 180.0f;   // Maximum yaw rate (deg/s)
```

### 2.3 Hardware Failure Handling

Document all hardware failure detection and response mechanisms:

```cpp
/**
 * GPS signal loss detection and recovery
 * 
 * FAILURE DETECTION:
 * - No position update for >3 seconds (GPS_LOSS_TIMEOUT)
 * - HDOP > 2.0 indicating poor satellite geometry
 * - <6 satellites visible (minimum for 3D fix)
 * 
 * RECOVERY ACTIONS:
 * 1. Switch to dead reckoning using IMU + compass
 * 2. If optical flow available, use vision-based positioning
 * 3. Final fallback: Position hold using barometer altitude only
 * 
 * SAFETY CONSIDERATIONS:
 * - Dead reckoning accuracy degrades over time (1% of distance traveled)
 * - Recovery requires manual intervention if all sensors fail
 * - Automatic RTL disabled without GPS - prevents flyaway
 */
```

## 3. Algorithm Explanation Standards

### 3.1 Mathematical Formula Documentation

All mathematical operations must include the underlying formulas and their sources:

```cpp
/**
 * Extended Kalman Filter prediction step
 * 
 * MATHEMATICAL BASIS:
 * State prediction: x(k+1|k) = f(x(k|k), u(k))
 * Covariance prediction: P(k+1|k) = F(k) * P(k|k) * F(k)' + Q(k)
 * 
 * Where:
 * - x(k|k) = current state estimate (position, velocity, attitude)
 * - u(k) = control input vector (accelerations, angular rates)
 * - F(k) = Jacobian of state transition function
 * - Q(k) = process noise covariance matrix
 * 
 * REFERENCE: "Estimation with Applications to Tracking and Navigation"
 *           by Bar-Shalom, Li, and Kirubarajan, Chapter 6
 */
void predictCovariance()
{
    // Calculate Jacobian matrix F for current state
    // F[i][j] = ∂f_i/∂x_j where f is the state transition function
    for (uint8_t i = 0; i < 24; i++) {
        for (uint8_t j = 0; j < 24; j++) {
            // Compute partial derivatives numerically using finite differences
            F[i][j] = calculateJacobianElement(i, j);
        }
    }
    
    // P = F * P * F' + Q (covariance prediction equation)
    // Using temporary matrix to avoid overwriting P during calculation
    Matrix24 tempP;
    for (uint8_t i = 0; i < 24; i++) {
        for (uint8_t j = 0; j < 24; j++) {
            tempP[i][j] = 0.0f;
            // Matrix multiplication: F * P
            for (uint8_t k = 0; k < 24; k++) {
                tempP[i][j] += F[i][k] * P[k][j];
            }
        }
    }
    
    // Complete the equation: (F * P) * F' + Q
    for (uint8_t i = 0; i < 24; i++) {
        for (uint8_t j = 0; j < 24; j++) {
            P[i][j] = Q[i][j]; // Start with process noise
            for (uint8_t k = 0; k < 24; k++) {
                P[i][j] += tempP[i][k] * F[j][k]; // Add F*P*F'
            }
        }
    }
}
```

### 3.2 Control Theory Implementation

Document control algorithms with block diagrams and transfer functions:

```cpp
/**
 * PID Controller Implementation for Rate Control
 * 
 * CONTROL LAW:
 * u(t) = Kp*e(t) + Ki*∫e(τ)dτ + Kd*de(t)/dt
 * 
 * DISCRETE IMPLEMENTATION:
 * u[n] = Kp*e[n] + Ki*sum(e[k]*dt) + Kd*(e[n]-e[n-1])/dt
 * 
 * BLOCK DIAGRAM:
 *  setpoint ──┬─► [P] ──┬─► output
 *             │         │
 *             ├─► [I] ──┤
 *             │         │  
 *             └─► [D] ──┘
 *             ▲
 *        feedback │
 * 
 * ANTI-WINDUP: Integrator clamped when output saturates
 * DERIVATIVE FILTER: Low-pass filter (τ=1/ωc) to reduce noise
 */
float pid_update(float setpoint, float measurement, float dt)
{
    // Calculate error (setpoint - actual)
    float error = setpoint - measurement;
    
    // Proportional term: directly proportional to current error
    float p_term = kp * error;
    
    // Integral term: accumulated error over time (with anti-windup)
    if (!output_saturated) {
        integrator += error * dt;
        // Clamp integrator to prevent excessive windup
        integrator = constrain_float(integrator, -integrator_max, integrator_max);
    }
    float i_term = ki * integrator;
    
    // Derivative term: rate of change of error (with filtering)
    float derivative = (error - previous_error) / dt;
    derivative_filtered = derivative_filtered * derivative_alpha + derivative * (1.0f - derivative_alpha);
    float d_term = kd * derivative_filtered;
    previous_error = error;
    
    // Combine terms and apply output limiting
    float output = p_term + i_term + d_term;
    return constrain_float(output, -output_max, output_max);
}
```

### 3.3 Numerical Methods Documentation

Explain numerical algorithms and their stability properties:

```cpp
/**
 * Runge-Kutta 4th order integration for attitude propagation
 * 
 * NUMERICAL METHOD:
 * y(n+1) = y(n) + (h/6)*(k1 + 2*k2 + 2*k3 + k4)
 * Where:
 * k1 = f(t(n), y(n))
 * k2 = f(t(n) + h/2, y(n) + h*k1/2)
 * k3 = f(t(n) + h/2, y(n) + h*k2/2)  
 * k4 = f(t(n) + h, y(n) + h*k3)
 * 
 * STABILITY: Stable for h < 2.8/|λ_max| where λ_max is largest eigenvalue
 * ACCURACY: O(h^4) truncation error per step, O(h^5) global error
 * 
 * QUATERNION CONSTRAINTS:
 * - Must normalize after each step to maintain unit quaternion
 * - Angular velocity in body frame: ω_body = [p, q, r]
 * - Quaternion derivative: q̇ = 0.5 * q ⊗ [0, ω_body]
 */
void integrate_attitude_rk4(Quaternion& quat, const Vector3f& ang_vel_body, float dt)
{
    // RK4 integration of quaternion differential equation
    // q̇ = 0.5 * q ⊗ ω where ω = [0, p, q, r]
    
    Quaternion k1, k2, k3, k4;
    Quaternion temp_quat;
    
    // k1 = f(t, q) = 0.5 * q * [0, ω]
    k1 = quat * Quaternion(0, ang_vel_body.x, ang_vel_body.y, ang_vel_body.z);
    k1 *= 0.5f;
    
    // k2 = f(t + h/2, q + h*k1/2)
    temp_quat = quat + k1 * (dt * 0.5f);
    temp_quat.normalize(); // Maintain unit quaternion constraint
    k2 = temp_quat * Quaternion(0, ang_vel_body.x, ang_vel_body.y, ang_vel_body.z);
    k2 *= 0.5f;
    
    // k3 = f(t + h/2, q + h*k2/2)  
    temp_quat = quat + k2 * (dt * 0.5f);
    temp_quat.normalize();
    k3 = temp_quat * Quaternion(0, ang_vel_body.x, ang_vel_body.y, ang_vel_body.z);
    k3 *= 0.5f;
    
    // k4 = f(t + h, q + h*k3)
    temp_quat = quat + k3 * dt;
    temp_quat.normalize();
    k4 = temp_quat * Quaternion(0, ang_vel_body.x, ang_vel_body.y, ang_vel_body.z);
    k4 *= 0.5f;
    
    // Final integration step: q(n+1) = q(n) + (dt/6)*(k1 + 2*k2 + 2*k3 + k4)
    quat = quat + (k1 + k2*2.0f + k3*2.0f + k4) * (dt / 6.0f);
    quat.normalize(); // Critical: maintain unit quaternion constraint
}
```

## 4. Variable and State Explanation Requirements

### 4.1 State Variable Documentation

All state variables must be documented with their physical meaning, units, and valid ranges:

```cpp
/**
 * EKF State Vector Documentation
 * 
 * STATE VECTOR LAYOUT (24 elements):
 * Index  | Variable        | Units     | Physical Meaning                    | Valid Range
 * -------|----------------|-----------|-------------------------------------|-------------
 * 0-2    | ang_error      | rad       | Attitude error (roll, pitch, yaw)  | ±π
 * 3-5    | velocity       | m/s       | NED velocity (north, east, down)   | ±100
 * 6-8    | position       | m         | NED position (north, east, down)   | unlimited
 * 9-11   | gyro_bias      | rad/s     | Gyroscope bias (x, y, z)          | ±0.5
 * 12-14  | gyro_scale     | -         | Gyroscope scale factor            | 0.9-1.1  
 * 15     | accel_zbias    | m/s²      | Z-axis accelerometer bias         | ±2.0
 * 16-18  | earth_magfield | gauss     | Earth magnetic field (N, E, D)    | ±1.0
 * 19-21  | body_magfield  | gauss     | Body-fixed magnetic field         | ±1.0
 * 22-23  | wind_vel       | m/s       | Wind velocity (north, east)       | ±50
 */
struct EKF_state_vector {
    Vector3f ang_error;      // Attitude error quaternion (small angle approximation)
    Vector3f velocity;       // Vehicle velocity in NED frame (m/s)
    Vector3f position;       // Vehicle position in NED frame relative to origin (m)
    Vector3f gyro_bias;      // Gyroscope bias estimates (rad/s)
    Vector3f gyro_scale;     // Gyroscope scale factor corrections (dimensionless)
    float accel_zbias;       // Z-axis accelerometer bias (m/s²)
    Vector3f earth_magfield; // Earth's magnetic field in NED frame (gauss)
    Vector3f body_magfield;  // Body-fixed magnetic field (hard iron bias) (gauss)
    Vector2f wind_vel;       // Wind velocity in NED frame (m/s)
};
```

### 4.2 Configuration Parameter Documentation

All configuration parameters must document their impact on system behavior:

```cpp
/**
 * Attitude Control Configuration Parameters
 * 
 * TUNING RELATIONSHIPS:
 * - Higher P gains → Faster response, potential oscillation
 * - Higher input_tc → Smoother control, slower response  
 * - Higher accel_max → More aggressive maneuvers, higher stress
 * 
 * SAFETY CONSIDERATIONS:
 * - P gains too high → Vehicle oscillation, loss of control
 * - P gains too low → Sluggish response, poor disturbance rejection
 * - accel_max too high → Structural stress, pilot disorientation
 */

// @Param: ANG_RLL_P
// @DisplayName: Roll axis angle controller P gain
// @Description: Converts roll angle error to desired roll rate. Higher values = faster correction but may cause oscillation
// @Range: 3.000 12.000
// @Units: 1/s
// @Increment: 0.5
// @User: Standard
// TUNING: Start at 4.5, increase for faster response, decrease if oscillating
// VEHICLE IMPACT: Affects roll authority and stability margins
AC_P _p_angle_roll;

// @Param: INPUT_TC  
// @DisplayName: Attitude control input time constant
// @Description: Time constant for attitude input shaping. Lower = more responsive, higher = smoother
// @Range: 0.1 0.5
// @Units: s  
// @Increment: 0.05
// @User: Advanced
// ALGORITHM: Used in sqrt controller: rate = sqrt(2*accel*error + rate_ff²)
// PERFORMANCE: Affects control smoothness vs responsiveness tradeoff
float _input_tc;
```

### 4.3 Complex Data Structure Documentation

Document complex data structures with memory layout and access patterns:

```cpp
/**
 * Circular Buffer for High-Rate Sensor Data
 * 
 * MEMORY LAYOUT:
 * - Fixed-size array with head/tail pointers
 * - Thread-safe using atomic operations
 * - Cache-friendly sequential access pattern
 * 
 * PERFORMANCE CHARACTERISTICS:
 * - O(1) insertion and retrieval
 * - Memory usage: N * sizeof(T) + overhead
 * - Lock-free for single producer, single consumer
 * 
 * OVERFLOW BEHAVIOR:
 * - Overwrites oldest data when full
 * - Maintains data integrity through atomic updates
 * - No dynamic memory allocation
 */
template<typename T, uint8_t SIZE>
class CircularBuffer {
private:
    T buffer[SIZE];              // Fixed-size data array
    volatile uint8_t head;       // Next write position (0 to SIZE-1)  
    volatile uint8_t tail;       // Next read position (0 to SIZE-1)
    volatile uint8_t count;      // Current number of elements (0 to SIZE)
    
public:
    /**
     * Add element to buffer (producer thread)
     * @param item Data to store
     * @return true if successful, false if buffer full
     * 
     * THREAD SAFETY: Safe for single producer
     * OVERFLOW: Overwrites oldest data if buffer full
     */
    bool push(const T& item) {
        // Atomic update to prevent race conditions
        uint8_t next_head = (head + 1) % SIZE;
        
        if (count >= SIZE) {
            // Buffer full - overwrite oldest data
            tail = (tail + 1) % SIZE; // Advance tail to drop oldest
        } else {
            count++; // Only increment if not full
        }
        
        buffer[head] = item;    // Store data
        head = next_head;       // Update head pointer atomically
        return true;
    }
};
```

## 5. Timing-Critical Code Comment Standards

### 5.1 Real-Time Control Loop Documentation

All control loops must document their timing requirements and constraints:

```cpp
/**
 * REAL-TIME REQUIREMENTS:
 * - Execution frequency: 400Hz (2.5ms period)
 * - Maximum jitter: ±0.1ms (4% of period)
 * - Deadline: Must complete within 2.0ms (80% of period)
 * - Priority: Highest (preempts all other tasks)
 * 
 * TIMING BREAKDOWN:
 * - Sensor read: 0.3ms (IMU data acquisition)
 * - State estimation: 0.8ms (EKF update)  
 * - Control calculation: 0.5ms (attitude/rate loops)
 * - Motor output: 0.2ms (PWM/DShot generation)
 * - Buffer: 0.2ms (margin for variations)
 * 
 * PERFORMANCE MONITORING:
 * - Loop time measured every cycle
 * - Overrun detection triggers performance alert
 * - Statistics logged for analysis
 */
void control_loop_400hz()
{
    // CRITICAL TIMING: Start of control cycle - record timestamp
    uint32_t loop_start_us = micros();
    
    // PHASE 1: Sensor acquisition (target: <300μs)
    // High-priority DMA-based IMU read to minimize latency
    read_imu_sensors();        // ~200μs - gyro/accel data via SPI DMA
    read_attitude_sensors();   // ~100μs - compass/baro if available
    
    // PHASE 2: State estimation (target: <800μs) 
    // EKF prediction and measurement updates
    if (ekf.healthy()) {
        ekf.update();          // ~600μs - Extended Kalman Filter
        update_navigation();   // ~200μs - Position/velocity estimates
    }
    
    // PHASE 3: Control computation (target: <500μs)
    // Cascaded control loops: attitude -> rate -> motor
    update_attitude_control(); // ~200μs - Attitude stabilization
    update_rate_control();     // ~200μs - Angular rate control  
    calculate_motor_output();  // ~100μs - Motor mixing algorithms
    
    // PHASE 4: Actuator output (target: <200μs)
    // Time-critical motor command transmission
    output_motor_commands();   // ~150μs - PWM/DShot output generation
    
    // TIMING VALIDATION: Check for deadline overruns
    uint32_t loop_time_us = micros() - loop_start_us;
    if (loop_time_us > 2000) { // 2ms deadline exceeded
        // PERFORMANCE ALERT: Log overrun for analysis
        perf_counter_count(perf_overrun_count);
        gcs().send_text(MAV_SEVERITY_WARNING, "Control loop overrun: %uμs", loop_time_us);
    }
    
    // Update performance statistics for monitoring
    perf_counter_set_val(perf_loop_time, loop_time_us);
}
```

### 5.2 Interrupt Handler Documentation

Document interrupt timing and priority requirements:

```cpp
/**
 * IMU Data Ready Interrupt Handler
 * 
 * INTERRUPT PRIORITY: Highest (priority 0 on STM32)
 * MAXIMUM LATENCY: <10μs from hardware interrupt to handler entry
 * EXECUTION TIME: <50μs total (must not block other interrupts)
 * FREQUENCY: Up to 8kHz (125μs period minimum)
 * 
 * CRITICAL CONSTRAINTS:
 * - No blocking operations (malloc, printf, delays)
 * - Minimal stack usage (<200 bytes)
 * - No floating-point operations (uses integer math only)
 * - Must preserve register state for preempted tasks
 * 
 * DATA FLOW:
 * 1. Hardware generates DRDY signal on GPIO
 * 2. NVIC triggers interrupt vector
 * 3. Handler reads sensor data via DMA
 * 4. Data queued for main loop processing
 * 5. Interrupt acknowledged and returns
 */
void __attribute__((interrupt)) imu_data_ready_handler(void)
{
    // TIMING CRITICAL: Minimize latency to data acquisition
    // Record precise timestamp immediately (hardware timer value)
    uint32_t sample_timestamp = timer_get_count();
    
    // Acknowledge interrupt early to minimize latency for other interrupts
    gpio_clear_interrupt_flag(IMU_DRDY_PIN);
    
    // FAST PATH: Queue DMA transfer for sensor data
    // Non-blocking operation - completes in background
    if (imu_dma_transfer_complete()) {
        // Previous transfer finished - start new read
        imu_dma_start_read(&imu_raw_data, sample_timestamp);
        
        // Update sample counter for main loop processing
        imu_sample_count++;
        
        // Set flag for main loop (atomic operation)
        imu_data_ready_flag = true;
    } else {
        // DMA still busy - increment overrun counter
        imu_overrun_count++;
    }
    
    // PERFORMANCE: Track interrupt execution time
    uint32_t handler_time = timer_get_count() - sample_timestamp;
    if (handler_time > 50) { // 50μs budget exceeded
        imu_timing_violation_count++;
    }
    
    // Return to interrupted task (automatic register restoration)
}
```

### 5.3 Scheduler Task Documentation

Document task priorities and scheduling requirements:

```cpp
/**
 * Real-Time Task Scheduler Configuration
 * 
 * SCHEDULING ALGORITHM: Rate monotonic scheduling (RMS)
 * - Higher frequency tasks get higher priority
 * - Utilization must be <69% for guaranteed schedulability
 * - Deadline = Period for all tasks
 * 
 * TASK PRIORITY ASSIGNMENT:
 * Priority 0: IMU interrupt handler (8kHz)
 * Priority 1: Fast control loop (400Hz) 
 * Priority 2: Medium loop (50Hz)
 * Priority 3: Slow loop (10Hz)
 * Priority 4: Background tasks (1Hz)
 * 
 * UTILIZATION ANALYSIS:
 * - Fast loop: 2.0ms / 2.5ms = 80% (within budget)
 * - Medium loop: 5.0ms / 20ms = 25%  
 * - Slow loop: 8.0ms / 100ms = 8%
 * - Total utilization: 80% + 25% + 8% = 113% > 100%
 * - Requires careful timing validation
 */

// Task execution time budget (microseconds)
#define FAST_LOOP_BUDGET_US    2000  // 400Hz task budget
#define MEDIUM_LOOP_BUDGET_US  5000  // 50Hz task budget  
#define SLOW_LOOP_BUDGET_US    8000  // 10Hz task budget

/**
 * Schedule and execute real-time tasks
 * 
 * SCHEDULING POLICY:
 * - Fixed priority preemptive scheduling
 * - Tasks suspended on deadline miss
 * - Performance monitoring and alerting
 */
void scheduler_run_tasks()
{
    uint32_t now_us = micros();
    
    // PRIORITY 1: Fast control loop (400Hz = 2500μs period)
    if (should_run_task(TASK_FAST_LOOP, now_us)) {
        uint32_t start_time = now_us;
        
        // Execute time-critical control functions
        control_loop_400hz();
        
        // Validate timing constraints
        uint32_t execution_time = micros() - start_time;
        if (execution_time > FAST_LOOP_BUDGET_US) {
            // DEADLINE MISS: Critical for flight safety
            task_deadline_miss_count[TASK_FAST_LOOP]++;
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Fast loop deadline miss: %uμs > %uμs", 
                           execution_time, FAST_LOOP_BUDGET_US);
        }
        
        update_task_stats(TASK_FAST_LOOP, execution_time);
    }
    
    // PRIORITY 2: Medium frequency tasks (50Hz = 20ms period)
    // Only run if fast loop completed on time
    if (task_on_schedule(TASK_FAST_LOOP) && should_run_task(TASK_MEDIUM_LOOP, now_us)) {
        // Execute navigation and telemetry updates
        navigation_update();    // ~2ms
        telemetry_update();     // ~1ms  
        mission_update();       // ~2ms
    }
}
```

## 6. TODO and FIXME Comment Standards

### 6.1 TODO Comment Format

All TODO comments must follow a structured format for tracking and prioritization:

```cpp
/**
 * TODO Comment Standard Format:
 * 
 * TODO: [Priority] [Category] [Assignee] [Date] - Description
 * DETAIL: Detailed explanation of what needs to be done
 * IMPACT: Impact on system performance/safety if not addressed
 * EFFORT: Estimated effort required (hours/days)
 * DEPENDS: Dependencies on other work or external factors
 */

// TODO: HIGH SAFETY @developer 2024-01-15 - Implement redundant GPS failover
// DETAIL: Add automatic switching to secondary GPS when primary fails
// IMPACT: Single point of failure for navigation system
// EFFORT: 2-3 days implementation + testing
// DEPENDS: Hardware support for dual GPS configuration
void gps_health_check() {
    // Current implementation only monitors primary GPS
    if (gps.status() < GPS::GPS_OK_FIX_3D) {
        gps_failsafe_trigger();
    }
}

// TODO: MEDIUM PERFORMANCE @team 2024-02-01 - Optimize matrix multiplication
// DETAIL: Replace nested loops with optimized BLAS calls or SIMD instructions  
// IMPACT: 15% reduction in EKF computation time possible
// EFFORT: 1 week research + implementation
// DEPENDS: Platform support for NEON/SSE instructions
void matrix_multiply_24x24(Matrix24& result, const Matrix24& a, const Matrix24& b) {
    // Current implementation uses basic nested loops
    for (int i = 0; i < 24; i++) {
        for (int j = 0; j < 24; j++) {
            result[i][j] = 0;
            for (int k = 0; k < 24; k++) {
                result[i][j] += a[i][k] * b[k][j];
            }
        }
    }
}
```

### 6.2 FIXME Comment Format

FIXME comments indicate bugs or issues that need immediate attention:

```cpp
/**
 * FIXME Comment Standard Format:
 * 
 * FIXME: [Severity] [Category] [Reporter] [Date] - Bug description  
 * SYMPTOMS: Observable behavior indicating the problem
 * ROOT_CAUSE: Analysis of underlying cause (if known)
 * WORKAROUND: Temporary solution or mitigation
 * RISK: Safety/operational risk if not fixed
 */

// FIXME: CRITICAL CONTROL @pilot_report 2024-01-10 - Attitude controller oscillation in strong wind
// SYMPTOMS: 2-3Hz oscillation in roll/pitch during wind >15m/s, amplitude increases over time
// ROOT_CAUSE: P gain too high for windy conditions, lacks gain scheduling
// WORKAROUND: Reduce ANG_RLL_P and ANG_PIT_P parameters in windy conditions  
// RISK: Oscillation can lead to structural failure or loss of control
void attitude_controller_update() {
    // Current fixed gains don't adapt to wind conditions
    float p_gain_roll = _p_angle_roll.kP();
    float p_gain_pitch = _p_angle_pitch.kP();
    
    // Apply P gains without wind compensation
    _rate_target_ang_vel.x = p_gain_roll * _angle_error.x;
    _rate_target_ang_vel.y = p_gain_pitch * _angle_error.y;
}

// FIXME: HIGH MEMORY @code_review 2024-01-08 - Memory leak in mission upload  
// SYMPTOMS: Available heap decreases by ~100 bytes per mission upload
// ROOT_CAUSE: Mission item storage not properly freed on upload failure
// WORKAROUND: Restart autopilot periodically to reclaim memory
// RISK: Eventually causes malloc failures and system instability
bool upload_mission(const mavlink_mission_item_t* items, uint16_t count) {
    // Allocate memory for mission storage
    mission_item_t* mission_buffer = (mission_item_t*)malloc(count * sizeof(mission_item_t));
    
    if (mission_buffer == nullptr) {
        return false; // Memory allocation failed
    }
    
    // Process mission items
    for (uint16_t i = 0; i < count; i++) {
        if (!convert_mission_item(items[i], mission_buffer[i])) {
            // Memory leak: mission_buffer not freed on conversion failure
            return false;
        }
    }
    
    // Store mission and free buffer
    store_mission(mission_buffer, count);
    free(mission_buffer);
    return true;
}
```

### 6.3 Development Issue Tracking

Link development issues to external tracking systems:

```cpp
// TODO: MEDIUM FEATURE @github_issue_1234 - Add support for CAN-based rangefinders
// GitHub: https://github.com/ArduPilot/ardupilot/issues/1234
// Discussion: https://discuss.ardupilot.org/t/can-rangefinder-support/45678
// MILESTONE: Release 4.5.0
// ASSIGNEE: @sensor_team

// FIXME: HIGH BUG @github_issue_5678 - Parameter corruption on power loss
// GitHub: https://github.com/ArduPilot/ardupilot/issues/5678  
// Bugzilla: https://ardupilot.bugzilla.org/show_bug.cgi?id=5678
// PRIORITY: Blocker for release 4.4.2
// ASSIGNEE: @storage_team
```

## 7. Comment Formatting and Style

### 7.1 Comment Block Formatting

Use consistent formatting for different types of comment blocks:

```cpp
/**
 * Multi-line function documentation
 * Use this format for all public functions
 * Start with /** and end with */
 */

/*
 * Multi-line implementation comments
 * Use this format for algorithm explanations
 * Start with /* and end with */
 */

// Single-line comments for brief explanations
// Use // for comments that fit on one line
```

### 7.2 Indentation and Alignment

Align comments with the code they describe:

```cpp
void example_function() {
    // Comment aligned with code block
    int local_variable = 0;
    
    if (condition) {
        // Comment aligned with conditional block
        perform_action();
        
        for (int i = 0; i < count; i++) {
            // Comment aligned with loop block  
            process_item(i);
        }
    }
}
```

### 7.3 Line Length and Wrapping

Keep comment lines to 100 characters maximum:

```cpp
// This is a good comment that fits within the 100-character limit and explains
// the algorithm clearly without requiring horizontal scrolling.

// BAD: This is a very long comment that exceeds the 100-character limit and forces developers to scroll horizontally to read the complete explanation which reduces readability.

// GOOD: This is a very long comment that has been properly wrapped at the 
// 100-character boundary to maintain readability while providing complete
// information about the algorithm or implementation details.
```

## 8. Examples and Best Practices

### 8.1 Before and After Examples

**Before (inadequate commenting):**
```cpp
void update_control() {
    Vector3f gyro = ins.get_gyro();
    Vector3f error = target - current;
    Vector3f output = pid.update(error);
    motors.set_output(output);
}
```

**After (comprehensive commenting):**
```cpp
/**
 * Update attitude control system
 * 
 * Implements cascaded PID control for vehicle stabilization:
 * 1. Attitude error calculation (target vs measured)
 * 2. PID controller generates rate commands  
 * 3. Motor mixing distributes commands to actuators
 * 
 * Called at 400Hz for stable control response
 */
void update_control() {
    // Get latest gyroscope measurements (rad/s in body frame)
    // High-rate sampling (8kHz) provides accurate angular velocity
    Vector3f gyro = ins.get_gyro();
    
    // Calculate attitude error (target - measured attitude)  
    // Error expressed as axis-angle representation for small angles
    Vector3f error = target - current;
    
    // PID controller converts attitude error to angular rate commands
    // Output units: rad/s (angular velocity in body frame)
    Vector3f output = pid.update(error);
    
    // Motor mixing: distribute rate commands to individual motors
    // Accounts for vehicle geometry and motor configuration
    motors.set_output(output);
}
```

### 8.2 Safety-Critical Example

**Comprehensive safety-critical code documentation:**

```cpp
/**
 * SAFETY-CRITICAL: Emergency motor cutoff system
 * 
 * This function immediately stops all motors in emergency situations.
 * Used as last resort when normal control systems fail.
 * 
 * TRIGGER CONDITIONS:
 * - Manual emergency stop activation (failsafe switch)
 * - Critical system failure (multiple sensor failures)
 * - Attitude control divergence (unrecoverable oscillation)
 * - Geofence violation in restricted airspace
 * 
 * SAFETY CONSIDERATIONS:
 * - Vehicle will drop immediately (no flight control)
 * - May cause hard landing or crash
 * - Only use when continued flight poses greater risk
 * - Cannot be overridden once activated (prevent accidental restart)
 * 
 * RECOVERY:
 * - Requires complete system restart to re-enable motors
 * - Manual safety switch reset required
 * - Pre-flight checks must pass before re-arming
 */
void emergency_motor_cutoff() {
    // CRITICAL: Disable all motor outputs immediately
    // Hardware-level cutoff prevents software interference
    hal.rcout->cork();  // Suspend PWM output updates
    
    // Set all motor outputs to minimum (motors off)
    // Loop unrolled for minimum execution time
    hal.rcout->write(0, 1000);  // Motor 1 - minimum PWM
    hal.rcout->write(1, 1000);  // Motor 2 - minimum PWM  
    hal.rcout->write(2, 1000);  // Motor 3 - minimum PWM
    hal.rcout->write(3, 1000);  // Motor 4 - minimum PWM
    
    hal.rcout->push();  // Force immediate output update
    
    // SAFETY INTERLOCK: Set hardware failsafe state
    // Prevents motor restart without complete system reset
    emergency_stop_active = true;
    arming.disarm(AP_Arming::Method::EMERGENCY);
    
    // LOG CRITICAL EVENT: Record emergency stop for investigation
    // Timestamp, reason, and system state preserved for analysis
    logger.write_emergency_stop(emergency_stop_reason, 
                                hal.scheduler->micros64(),
                                get_system_state());
    
    // NOTIFY GROUND CONTROL: Send immediate alert
    // High-priority message bypasses normal telemetry queuing
    gcs().send_text(MAV_SEVERITY_EMERGENCY, 
                   "EMERGENCY MOTOR CUTOFF ACTIVATED: %s", 
                   emergency_stop_reason_string());
    
    // HARDWARE INDICATOR: Activate emergency beacon/lights
    // Visual indication for search and rescue operations
    if (hal.gpio->pin_valid(LED_EMERGENCY_PIN)) {
        hal.gpio->write(LED_EMERGENCY_PIN, 1);  // Turn on emergency LED
    }
}
```

### 8.3 Algorithm Documentation Example

**Complete algorithm documentation with mathematics:**

```cpp
/**
 * Complementary Filter for Attitude Estimation
 * 
 * MATHEMATICAL FOUNDATION:
 * Combines high-frequency gyroscope data with low-frequency accelerometer
 * and magnetometer measurements to estimate vehicle attitude.
 * 
 * TRANSFER FUNCTION:
 * H_gyro(s) = τs/(τs + 1)     - High-pass filter for gyroscope
 * H_accel(s) = 1/(τs + 1)     - Low-pass filter for accelerometer  
 * τ = filter time constant
 * 
 * DISCRETE IMPLEMENTATION:
 * α = dt/(τ + dt)             - Filter coefficient
 * attitude = (1-α) * (attitude + gyro*dt) + α * accel_attitude
 * 
 * PARAMETER SELECTION:
 * τ = 0.5s typical (adjustable based on vibration environment)
 * - Smaller τ: More responsive, more noise
 * - Larger τ: Less responsive, less noise
 * 
 * REFERENCE: "Complementary filter design on the special orthogonal group SO(3)"
 *           by Robert Mahony, Tarek Hamel, and Jean-Michel Pflimlin
 */
void complementary_filter_update(float dt) {
    // Read sensor measurements
    Vector3f gyro_rads = ins.get_gyro();           // Angular velocity (rad/s)
    Vector3f accel_mps2 = ins.get_accel();         // Linear acceleration (m/s²)  
    Vector3f mag_gauss = compass.get_field();      // Magnetic field (gauss)
    
    // STEP 1: Propagate attitude using gyroscope (high-frequency component)
    // Integration: θ(k+1) = θ(k) + ω * dt
    // Quaternion integration: q(k+1) = q(k) * exp(0.5 * ω * dt)
    Quaternion gyro_rotation;
    Vector3f rotation_vector = gyro_rads * dt;
    gyro_rotation.from_axis_angle(rotation_vector);
    
    Quaternion attitude_predicted = attitude_estimate * gyro_rotation;
    attitude_predicted.normalize();
    
    // STEP 2: Calculate reference attitude from accelerometer + magnetometer
    // Assumes: 1) Accelerometer measures gravity when not accelerating
    //         2) Magnetometer points toward magnetic north
    
    // Normalize accelerometer (remove magnitude, keep direction)
    Vector3f accel_normalized = accel_mps2;
    if (accel_normalized.length() > 0.1f) {  // Avoid division by zero
        accel_normalized.normalize();
        
        // Calculate roll and pitch from accelerometer
        // roll = atan2(-accel_y, -accel_z)
        // pitch = asin(accel_x)  
        float roll_accel = atan2f(-accel_normalized.y, -accel_normalized.z);
        float pitch_accel = asinf(accel_normalized.x);
        
        // Calculate yaw from magnetometer (compensated for roll/pitch)
        Vector3f mag_horizontal = mag_gauss;
        // Rotate magnetometer reading to horizontal plane
        // ... [detailed magnetometer tilt compensation math] ...
        float yaw_mag = atan2f(mag_horizontal.y, mag_horizontal.x);
        
        // Convert Euler angles to quaternion reference
        Quaternion attitude_reference;
        attitude_reference.from_euler(roll_accel, pitch_accel, yaw_mag);
        
        // STEP 3: Complementary filter fusion
        // α = dt/(τ + dt) where τ is time constant
        const float time_constant = 0.5f;  // 0.5 second time constant
        float alpha = dt / (time_constant + dt);
        
        // Quaternion SLERP (spherical linear interpolation) for smooth blending
        // attitude = slerp(attitude_predicted, attitude_reference, α)
        attitude_estimate = attitude_predicted.slerp(attitude_reference, alpha);
        attitude_estimate.normalize();
    } else {
        // High acceleration - trust gyroscope only
        attitude_estimate = attitude_predicted;
    }
    
    // Update attitude error for next iteration
    previous_attitude = attitude_estimate;
}
```

---

## Conclusion

These inline comment guidelines ensure that ArduPilot source code remains accessible, maintainable, and safe for developers working on safety-critical autonomous vehicle control systems. By following these standards, we create documentation that serves both immediate development needs and long-term system maintenance requirements.

Remember: **Clear comments prevent accidents.** In a system controlling autonomous vehicles, understanding the code completely is not just good practice—it's a safety requirement.

For questions about these guidelines or suggestions for improvements, please engage with the ArduPilot development community through the official forums and GitHub discussions.