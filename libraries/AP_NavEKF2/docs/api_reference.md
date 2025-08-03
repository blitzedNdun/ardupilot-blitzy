# AP_NavEKF2 API Reference

## Overview

This document provides comprehensive API reference documentation for the ArduPilot NavEKF2 library, which implements a 24-state Extended Kalman Filter for autonomous vehicle navigation. The NavEKF2 system provides robust sensor fusion combining inertial measurement units (IMU), GPS, magnetometer, barometer, optical flow, and external navigation sensors to estimate vehicle position, velocity, and attitude.

The API is organized into two primary classes:
- **NavEKF2**: Frontend interface providing high-level navigation functions
- **NavEKF2_core**: Backend implementation handling detailed filter operations

## Architecture Overview

The NavEKF2 system operates with multiple core instances for redundancy and reliability:
- Multiple EKF cores can run simultaneously for fault tolerance
- Primary core selection based on health metrics and innovation consistency
- Automatic failover between cores when health degrades
- Support for different sensor configurations per core

**Core Features:**
- 24-state Extended Kalman Filter implementation
- Multi-sensor fusion with automatic health monitoring
- Position hold accuracy within 1-2 meters with GPS
- Centimeter-level precision with RTK GPS integration
- Optical flow integration for GPS-denied environments
- External navigation system integration (Visual-Inertial Odometry)
- Comprehensive fault detection and recovery mechanisms

---

## NavEKF2 Frontend Class

The NavEKF2 class provides the primary interface for navigation filter operations, managing multiple core instances and providing unified access to navigation state estimates.

### Constructor and Lifecycle Management

#### NavEKF2()
```cpp
NavEKF2();
```
**Brief**: Default constructor for NavEKF2 frontend interface

**Details**: Initializes the NavEKF2 frontend with default parameters. The constructor sets up parameter storage, initializes core management structures, and prepares the system for filter initialization. Multiple EKF cores are allocated based on the configured IMU mask.

**Parameters**: None

**Returns**: N/A (Constructor)

**Usage Example**:
```cpp
NavEKF2 ekf2;
if (!ekf2.InitialiseFilter()) {
    // Handle initialization failure
    gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 initialization failed");
}
```

**Note**: Constructor only prepares the system; call `InitialiseFilter()` to begin operation
**Warning**: Do not use navigation estimates until successful initialization

---

#### bool InitialiseFilter(void)
```cpp
bool InitialiseFilter(void);
```
**Brief**: Initialize the Extended Kalman Filter and prepare for operation

**Details**: Performs comprehensive filter initialization including IMU core allocation, parameter validation, sensor driver initialization, and initial state estimation. The function allocates memory for EKF cores based on the configured IMU mask and performs initial attitude estimation from accelerometer and magnetometer readings.

**Parameters**: None

**Returns**: 
- **bool**: `true` if initialization successful, `false` if initialization failed

**Validation Rules**:
- At least one valid IMU must be detected
- Parameter configuration must be valid
- Sufficient memory must be available for core allocation
- Initial sensor readings must be within acceptable ranges

**Performance Requirements**:
- Initialization completes within 2-3 seconds
- Memory allocation based on configured core count
- Automatic sensor discovery and health validation

**Usage Example**:
```cpp
NavEKF2 ekf2;
if (ekf2.InitialiseFilter()) {
    gcs().send_text(MAV_SEVERITY_INFO, "EKF2 initialized successfully");
    // Continue with normal operation
} else {
    // Check failure reason and attempt recovery
    char failure_msg[256];
    if (!ekf2.pre_arm_check(failure_msg, sizeof(failure_msg))) {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 init failed: %s", failure_msg);
    }
}
```

**Note**: Call this method before using any navigation estimates
**Warning**: Initialization failure indicates serious hardware or configuration problems

---

#### void UpdateFilter(void)
```cpp
void UpdateFilter(void);
```
**Brief**: Update Extended Kalman Filter states with latest sensor measurements

**Details**: Performs complete filter update cycle including state prediction, measurement updates, and health monitoring. This method should be called at regular intervals (typically 400Hz) whenever new IMU data is available. The function coordinates updates across all active EKF cores and manages primary core selection.

**Parameters**: None

**Returns**: void

**Performance Requirements**:
- Execute at 400Hz minimum for stable operation
- Complete processing within 2.5ms for real-time performance
- Manage multiple EKF cores simultaneously
- Automatic sensor data synchronization

**Usage Example**:
```cpp
// In main flight control loop
void update_navigation() {
    // Update filter with latest sensor data
    ekf2.UpdateFilter();
    
    // Check filter health after update
    if (!ekf2.healthy()) {
        // Handle unhealthy filter condition
        trigger_failsafe("EKF2 unhealthy");
    }
}
```

**Note**: Call this method at consistent intervals for optimal performance
**Warning**: Irregular update timing can degrade navigation accuracy

---

### System Health and Status

#### bool healthy(void) const
```cpp
bool healthy(void) const;
```
**Brief**: Check consolidated filter health status across all active cores

**Details**: Evaluates multiple health metrics including innovation consistency, numerical stability, sensor health, and alignment status. Returns overall system health considering all active EKF cores and their individual health metrics.

**Parameters**: None

**Returns**:
- **bool**: `true` if filter is healthy and safe for flight control, `false` if unhealthy

**Health Criteria**:
- No numerical faults (NaN values, matrix conditioning)
- Innovation consistency within acceptable limits
- Primary core successfully aligned and stable
- Sensor health indicators within normal ranges
- Filter has been running for minimum stabilization period (1 second)

**Usage Example**:
```cpp
bool pre_flight_checks() {
    if (!ekf2.healthy()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 not healthy for flight");
        return false;
    }
    
    // Additional pre-flight validation
    nav_filter_status status;
    ekf2.getFilterStatus(status);
    if (!status.flags.attitude || !status.flags.horiz_pos_rel) {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 insufficient navigation solution");
        return false;
    }
    
    return true;
}
```

**Note**: Check health status before using navigation estimates for flight control
**Warning**: Flying with unhealthy EKF can result in loss of vehicle control

---

#### bool pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
```cpp
bool pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const;
```
**Brief**: Comprehensive pre-arm safety validation with detailed failure reporting

**Details**: Performs extensive validation of filter readiness for vehicle arming including sensor health, alignment status, innovation consistency, and configuration validation. Provides detailed failure messages for troubleshooting when checks fail.

**Parameters**:
- **failure_msg** `[out]`: Buffer for detailed failure description
- **failure_msg_len** `[in]`: Maximum length of failure message buffer

**Returns**:
- **bool**: `true` if all pre-arm checks pass, `false` if any check fails

**Validation Checks**:
- Filter initialization and core allocation successful
- IMU sensor health and calibration validation
- GPS signal quality and accuracy assessment
- Magnetometer calibration and interference checking
- Barometer functionality and consistency validation
- EKF alignment completion (tilt and yaw)
- Innovation consistency within flight-safe limits

**Usage Example**:
```cpp
bool check_arming_ekf() {
    char failure_msg[256];
    if (!ekf2.pre_arm_check(failure_msg, sizeof(failure_msg))) {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 pre-arm fail: %s", failure_msg);
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, 
                                LogErrorCode::PREARM_CHECK_FAILED);
        return false;
    }
    return true;
}
```

**Note**: Pre-arm checks are more stringent than runtime health checks
**Warning**: Never arm vehicle when pre-arm checks fail

---

#### int8_t getPrimaryCoreIndex(void) const
```cpp
int8_t getPrimaryCoreIndex(void) const;
```
**Brief**: Get the index of the currently active primary EKF core

**Details**: Returns the core index currently selected as primary for navigation output. Primary core selection is based on health metrics, innovation consistency, and alignment status. The system automatically switches primary cores when better alternatives are available.

**Parameters**: None

**Returns**:
- **int8_t**: Primary core index (0-based), or -1 if no primary core selected

**Core Selection Criteria**:
- Lowest error score among healthy cores
- Complete tilt and yaw alignment
- Innovation consistency within acceptable limits
- Stable operation without recent faults

**Usage Example**:
```cpp
void log_navigation_status() {
    int8_t primary_core = ekf2.getPrimaryCoreIndex();
    if (primary_core >= 0) {
        gcs().send_text(MAV_SEVERITY_INFO, "Primary EKF2 core: %d", primary_core);
        
        // Log core-specific metrics
        nav_filter_status status;
        ekf2.getFilterStatus(status);
        Log_Write_EKF_Core_Status(primary_core, status);
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "No primary EKF2 core selected");
    }
}
```

**Note**: Primary core can change during flight for optimal performance
**Warning**: Monitor core switches as they may indicate sensor or filter issues

---

#### uint8_t activeCores(void) const
```cpp
uint8_t activeCores(void) const;
```
**Brief**: Get the number of currently active EKF cores

**Details**: Returns the count of EKF cores that have been successfully initialized and are currently running. This number depends on the configured IMU mask and successful core initialization.

**Parameters**: None

**Returns**:
- **uint8_t**: Number of active EKF cores (typically 1-3)

**Usage Example**:
```cpp
void system_status_report() {
    uint8_t cores = ekf2.activeCores();
    int8_t primary = ekf2.getPrimaryCoreIndex();
    
    gcs().send_text(MAV_SEVERITY_INFO, "EKF2: %u cores active, primary %d", 
                    cores, primary);
    
    // Log redundancy status
    if (cores < 2) {
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF2: Limited redundancy");
    }
}
```

**Note**: Multiple active cores provide redundancy and fault tolerance
**Warning**: Single core operation reduces system reliability

---

### Position and Velocity Estimation

#### bool getPosNE(Vector2p &posNE) const
```cpp
bool getPosNE(Vector2p &posNE) const;
```
**Brief**: Get North-East position estimate relative to EKF origin

**Details**: Returns the latest calculated NE position relative to the filter's reference origin. Position is provided in North-East-Down (NED) coordinate frame with North positive and East positive. If a high-quality calculated solution is not available, the function provides the best available estimate but returns false to indicate reduced reliability.

**Parameters**:
- **posNE** `[out]`: North-East position vector in meters, high precision format

**Returns**:
- **bool**: `true` if calculated solution available and suitable for flight control, `false` if estimate degraded

**Coordinate System**:
- **North**: Positive values indicate position north of origin
- **East**: Positive values indicate position east of origin
- **Origin**: Set by `setOriginLLH()` or automatically from GPS first fix
- **Precision**: High-precision format supports large coordinate values

**Usage Example**:
```cpp
void update_position_control() {
    Vector2p pos_ne;
    if (ekf2.getPosNE(pos_ne)) {
        // High-quality position available for control
        position_control.set_position_target_NE(pos_ne.x, pos_ne.y);
    } else {
        // Degraded position estimate - use with caution
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF2 position estimate degraded");
        // Consider switching to failsafe mode
        if (!position_control.is_active_xy()) {
            set_mode(Mode::Number::ALT_HOLD, ModeReason::EKF_INAV_CHECK);
        }
    }
}
```

**Note**: Check return value before using position for critical flight control
**Warning**: Using degraded position estimates can lead to navigation errors

---

#### bool getPosD(postype_t &posD) const
```cpp
bool getPosD(postype_t &posD) const;
```
**Brief**: Get Down position estimate relative to EKF origin

**Details**: Returns the latest calculated vertical position in the Down direction relative to the filter's reference origin. Positive values indicate position below the origin (lower altitude). The estimate combines data from barometer, GPS, rangefinder, and other height sensors through optimal sensor fusion.

**Parameters**:
- **posD** `[out]`: Down position in meters relative to origin (positive = below origin)

**Returns**:
- **bool**: `true` if calculated solution available for flight control, `false` if estimate degraded

**Height Reference System**:
- **Positive Down**: Below origin altitude (standard aviation NED convention)
- **Origin Height**: Set by first GPS fix or manual origin setting
- **Sensor Fusion**: Combines barometer, GPS, rangefinder when available
- **Accuracy**: Typically ±0.5m with barometer, ±0.1m with rangefinder

**Usage Example**:
```cpp
void altitude_control_update() {
    postype_t pos_down;
    if (ekf2.getPosD(pos_down)) {
        // Convert NED down to altitude above origin
        float altitude_rel = -pos_down;  // Convert down to up
        
        altitude_control.set_altitude_target(altitude_rel);
        
        // Log for analysis
        Log_Write_POS(pos_down, altitude_rel);
    } else {
        // Height estimate degraded
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF2 height estimate unreliable");
        
        // Consider altitude-related failsafe
        if (failsafe.ekf_height) {
            do_RTL();
        }
    }
}
```

**Note**: Always check return value for flight-critical altitude control
**Warning**: Degraded height estimates can cause altitude control instability

---

#### void getVelNED(Vector3f &vel) const
```cpp
void getVelNED(Vector3f &vel) const;
```
**Brief**: Get velocity estimate in North-East-Down coordinate frame

**Details**: Returns the current velocity estimate in NED coordinates derived from sensor fusion of GPS velocity, accelerometer integration, and optical flow data. Velocity estimates are continuously updated and smoothed for control system use.

**Parameters**:
- **vel** `[out]`: Velocity vector in NED frame (m/s)
  - **vel.x**: North velocity (positive = moving north)
  - **vel.y**: East velocity (positive = moving east)  
  - **vel.z**: Down velocity (positive = descending)

**Returns**: void

**Velocity Characteristics**:
- **Update Rate**: 400Hz for smooth control integration
- **Accuracy**: ±0.1 m/s with GPS, ±0.3 m/s with visual odometry
- **Sensor Fusion**: GPS velocity, accelerometer integration, optical flow
- **Filtering**: Kalman filtered for optimal noise reduction

**Usage Example**:
```cpp
void velocity_control_update() {
    Vector3f vel_ned;
    ekf2.getVelNED(vel_ned);
    
    // Use velocity for control loops
    velocity_controller.set_velocity(vel_ned.x, vel_ned.y);
    
    // Check velocity limits for safety
    float horizontal_speed = vel_ned.xy().length();
    if (horizontal_speed > velocity_limit_max) {
        gcs().send_text(MAV_SEVERITY_WARNING, "High horizontal speed: %.1f m/s", 
                        horizontal_speed);
    }
    
    // Log velocity data
    Log_Write_VELOCITY(vel_ned.x, vel_ned.y, vel_ned.z, horizontal_speed);
}
```

**Note**: Velocity estimates are always available, even with degraded position
**Warning**: High velocity noise may indicate sensor or vibration issues

---

#### bool getAirSpdVec(Vector3f &vel) const
```cpp
bool getAirSpdVec(Vector3f &vel) const;
```
**Brief**: Get true airspeed vector estimate in body coordinate frame

**Details**: Returns the estimated true airspeed vector relative to the surrounding air mass in vehicle body coordinates. This estimate combines airspeed sensor measurements with ground velocity and wind estimates to provide accurate air-relative velocity information crucial for fixed-wing aircraft control.

**Parameters**:
- **vel** `[out]`: Airspeed vector in body frame (m/s)
  - **vel.x**: Forward airspeed (positive = forward motion through air)
  - **vel.y**: Right airspeed (positive = right sideslip)
  - **vel.z**: Down airspeed (positive = descending through air)

**Returns**:
- **bool**: `true` if airspeed estimate available, `false` if unavailable

**Airspeed Estimation**:
- **Sensor Requirements**: Airspeed sensor, GPS velocity, or synthetic estimation
- **Wind Compensation**: Accounts for estimated wind velocity
- **Body Frame**: Aligned with vehicle longitudinal, lateral, and vertical axes
- **Accuracy**: ±0.5 m/s with calibrated airspeed sensor

**Usage Example**:
```cpp
void airspeed_control_update() {
    Vector3f airspeed_body;
    if (ekf2.getAirSpdVec(airspeed_body)) {
        // Use airspeed for fixed-wing control
        float forward_airspeed = airspeed_body.x;
        float sideslip_airspeed = airspeed_body.y;
        
        airspeed_controller.set_airspeed_target(forward_airspeed);
        
        // Monitor sideslip for coordination
        if (fabsf(sideslip_airspeed) > sideslip_limit) {
            gcs().send_text(MAV_SEVERITY_INFO, "High sideslip: %.1f m/s", sideslip_airspeed);
        }
        
        Log_Write_AIRSPEED(forward_airspeed, sideslip_airspeed, airspeed_body.z);
    } else {
        // No airspeed available - use ground speed estimate
        Vector3f vel_ned;
        ekf2.getVelNED(vel_ned);
        float ground_speed = vel_ned.xy().length();
        
        gcs().send_text(MAV_SEVERITY_INFO, "No airspeed - using ground speed: %.1f", ground_speed);
        airspeed_controller.set_airspeed_target(ground_speed);
    }
}
```

**Note**: Airspeed estimates require airspeed sensor or sufficient GPS velocity data
**Warning**: Invalid airspeed estimates can severely impact fixed-wing flight performance

---

#### float getPosDownDerivative() const
```cpp
float getPosDownDerivative() const;
```
**Brief**: Get rate of change of vertical position (climb/descent rate)

**Details**: Returns the instantaneous rate of change of the Down position (dPosD/dt), which represents the vertical velocity. This value may differ from the Z component of the velocity state due to height corrections and filtering in the EKF, but remains kinematically consistent with the position estimate.

**Parameters**: None

**Returns**:
- **float**: Vertical position rate of change in m/s (positive = descending, negative = climbing)

**Vertical Rate Characteristics**:
- **Kinematic Consistency**: Always consistent with integrated position
- **EKF Filtering**: Incorporates height corrections and sensor fusion
- **Sign Convention**: Positive values indicate descent (increasing Down position)
- **Smoothing**: Filtered to reduce noise for control system use

**Usage Example**:
```cpp
void vertical_velocity_control() {
    float climb_rate = -ekf2.getPosDownDerivative();  // Convert to climb rate (up positive)
    
    // Use for altitude control
    altitude_controller.set_rate_target(climb_rate);
    
    // Monitor for rapid altitude changes
    if (fabsf(climb_rate) > max_climb_rate) {
        gcs().send_text(MAV_SEVERITY_WARNING, "High climb rate: %.1f m/s", climb_rate);
        
        // Consider rate limiting
        if (climb_rate > max_climb_rate) {
            climb_rate = max_climb_rate;
        } else if (climb_rate < -max_climb_rate) {
            climb_rate = -max_climb_rate;
        }
        
        altitude_controller.set_rate_target(climb_rate);
    }
    
    Log_Write_CLIMB_RATE(climb_rate, getPosDownDerivative());
}
```

**Note**: This derivative provides kinematically consistent vertical rate
**Warning**: Use this for altitude control rather than raw velocity Z component

---

### Attitude and Orientation

#### void getEulerAngles(Vector3f &eulers) const
```cpp
void getEulerAngles(Vector3f &eulers) const;
```
**Brief**: Get current attitude estimate in Euler angles with trim compensation

**Details**: Returns the vehicle's attitude as Euler angles (roll, pitch, yaw) in radians, with automatic trim compensation applied. The angles represent the rotation from North-East-Down (NED) frame to body frame, following standard aerospace conventions.

**Parameters**:
- **eulers** `[out]`: Euler angles in radians
  - **eulers.x**: Roll angle (rotation about body X-axis, positive = right wing down)
  - **eulers.y**: Pitch angle (rotation about body Y-axis, positive = nose up)
  - **eulers.z**: Yaw angle (rotation about body Z-axis, positive = clockwise from north)

**Returns**: void

**Angle Conventions**:
- **Roll**: ±π radians, positive right wing down
- **Pitch**: ±π/2 radians, positive nose up  
- **Yaw**: 0 to 2π radians, 0 = north, π/2 = east
- **Trim Compensation**: Vehicle-specific trim automatically subtracted

**Usage Example**:
```cpp
void attitude_control_update() {
    Vector3f euler_angles;
    ekf2.getEulerAngles(euler_angles);
    
    // Convert to degrees for display and control
    float roll_deg = degrees(euler_angles.x);
    float pitch_deg = degrees(euler_angles.y);
    float yaw_deg = degrees(euler_angles.z);
    
    // Use for attitude control
    attitude_control.set_attitude_target(euler_angles);
    
    // Check for extreme attitudes
    if (fabsf(roll_deg) > max_roll_angle || fabsf(pitch_deg) > max_pitch_angle) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Extreme attitude: R%.1f P%.1f Y%.1f", 
                        roll_deg, pitch_deg, yaw_deg);
    }
    
    // Log attitude data
    Log_Write_ATTITUDE(roll_deg, pitch_deg, yaw_deg);
}
```

**Note**: Euler angles are trim-compensated for actual vehicle attitude
**Warning**: Euler angles have singularities at ±90° pitch - use quaternions for aerobatics

---

#### void getRotationBodyToNED(Matrix3f &mat) const
```cpp
void getRotationBodyToNED(Matrix3f &mat) const;
```
**Brief**: Get rotation matrix from body frame to North-East-Down frame

**Details**: Returns the direction cosine matrix (DCM) that transforms vectors from vehicle body coordinates to the North-East-Down navigation frame. This matrix represents the complete 3D orientation of the vehicle relative to the Earth reference frame.

**Parameters**:
- **mat** `[out]`: 3x3 rotation matrix for body-to-NED transformation

**Returns**: void

**Matrix Properties**:
- **Orthogonal Matrix**: Rows and columns are orthonormal vectors
- **Determinant**: +1 (proper rotation, no reflection)
- **Inverse**: Transpose provides NED-to-body transformation
- **Applications**: Vector transformation, direction calculations, attitude representation

**Usage Example**:
```cpp
void navigation_vector_transform() {
    Matrix3f body_to_ned;
    ekf2.getRotationBodyToNED(body_to_ned);
    
    // Transform body-frame velocity to NED frame
    Vector3f velocity_body = {10.0f, 2.0f, -1.0f};  // Forward, right, up in body frame
    Vector3f velocity_ned = body_to_ned * velocity_body;
    
    gcs().send_text(MAV_SEVERITY_INFO, "Body vel: [%.1f,%.1f,%.1f] -> NED vel: [%.1f,%.1f,%.1f]",
                    velocity_body.x, velocity_body.y, velocity_body.z,
                    velocity_ned.x, velocity_ned.y, velocity_ned.z);
    
    // Extract heading from matrix
    float heading_rad = atan2f(body_to_ned[0][1], body_to_ned[0][0]);
    float heading_deg = degrees(heading_rad);
    
    Log_Write_HEADING(heading_deg);
}
```

**Note**: DCM provides complete orientation without singularities
**Warning**: Ensure matrix orthogonality for accurate transformations

---

#### void getQuaternion(Quaternion &quat) const
```cpp
void getQuaternion(Quaternion &quat) const;
```
**Brief**: Get attitude quaternion representing rotation from NED to body frame

**Details**: Returns the unit quaternion representing the vehicle's attitude. The quaternion describes the rotation from the North-East-Down navigation frame to the vehicle body frame, providing a singularity-free attitude representation suitable for advanced flight control algorithms.

**Parameters**:
- **quat** `[out]`: Unit quaternion representing NED-to-body rotation
  - **quat.q1**: Scalar component (w)
  - **quat.q2**: Vector X component (i)
  - **quat.q3**: Vector Y component (j)
  - **quat.q4**: Vector Z component (k)

**Returns**: void

**Quaternion Properties**:
- **Unit Quaternion**: |q| = 1 for valid rotation
- **No Singularities**: Valid for all possible attitudes
- **Composition**: Quaternion multiplication for attitude composition
- **Interpolation**: Supports smooth attitude interpolation (SLERP)

**Usage Example**:
```cpp
void advanced_attitude_control() {
    Quaternion current_attitude;
    ekf2.getQuaternion(current_attitude);
    
    // Ensure quaternion is normalized
    current_attitude.normalize();
    
    // Use quaternion for advanced control
    attitude_controller.set_attitude_target_quat(current_attitude);
    
    // Extract Euler angles if needed
    Vector3f euler;
    current_attitude.to_euler(euler.x, euler.y, euler.z);
    
    // Interpolate between attitudes for smooth transitions
    Quaternion target_attitude = generate_target_quaternion();
    float slerp_rate = 0.1f;  // 10% interpolation per step
    Quaternion interpolated = current_attitude.slerp(target_attitude, slerp_rate);
    
    Log_Write_QUATERNION(current_attitude.q1, current_attitude.q2, 
                         current_attitude.q3, current_attitude.q4);
}
```

**Note**: Quaternions provide the most robust attitude representation
**Warning**: Always normalize quaternions before use in flight control

---

### Sensor Data Integration

#### void writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride)
```cpp
void writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, 
                     const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, 
                     const Vector3f &posOffset, float heightOverride);
```
**Brief**: Input optical flow measurements for GPS-denied navigation

**Details**: Provides optical flow sensor data to the EKF for position estimation when GPS is unavailable or unreliable. The optical flow measurements are integrated with IMU data to maintain position hold and enable autonomous navigation in GPS-denied environments such as indoor spaces or under bridges.

**Parameters**:
- **rawFlowQuality** `[in]`: Flow measurement quality (0-255, 255 = best quality)
- **rawFlowRates** `[in]`: Optical flow rates in rad/sec about sensor X and Y axes
- **rawGyroRates** `[in]`: Sensor rotation rates in rad/sec from flow sensor's internal gyro
- **msecFlowMeas** `[in]`: Scheduler timestamp when measurement was received (milliseconds)
- **posOffset** `[in]`: XYZ sensor position in body frame relative to IMU (meters)
- **heightOverride** `[in]`: Fixed height above ground for rovers (meters), 0 if not used

**Returns**: void

**Flow Sensor Integration**:
- **Quality Threshold**: Measurements with quality < 50 typically rejected
- **Sign Convention**: Right-hand rotation produces positive flow and gyro rates
- **Height Dependency**: Flow accuracy decreases with altitude above ground
- **Compensation**: Internal gyro used to remove vehicle rotation effects

**Usage Example**:
```cpp
void process_optical_flow_sensor() {
    // Read data from optical flow sensor
    OpticalFlow_sensor flow_sensor;
    if (flow_sensor.read_measurement()) {
        Vector2f flow_rates = {flow_sensor.flow_x, flow_sensor.flow_y};
        Vector2f gyro_rates = {flow_sensor.gyro_x, flow_sensor.gyro_y};
        
        // Sensor mounting position relative to IMU
        Vector3f sensor_offset = {0.05f, 0.02f, -0.08f};  // 5cm forward, 2cm right, 8cm down
        
        // Send to EKF for processing
        ekf2.writeOptFlowMeas(flow_sensor.quality, flow_rates, gyro_rates,
                             AP_HAL::millis(), sensor_offset, 0.0f);
        
        // Log flow data for analysis
        Log_Write_OPTICAL_FLOW(flow_sensor.quality, flow_rates.x, flow_rates.y);
        
        // Monitor flow health
        if (flow_sensor.quality < 100) {
            gcs().send_text(MAV_SEVERITY_INFO, "Flow quality degraded: %u", flow_sensor.quality);
        }
    }
}
```

**Note**: Optical flow enables position hold without GPS in good lighting conditions
**Warning**: Flow measurements become unreliable above 10-15 meters altitude

---

#### void writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms)
```cpp
void writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, 
                    float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, 
                    uint32_t resetTime_ms);
```
**Brief**: Input external navigation system position and attitude measurements

**Details**: Integrates position and attitude data from external navigation systems such as Visual-Inertial Odometry (VIO), motion capture systems, or external SLAM algorithms. This enables high-precision navigation in environments where GPS is unavailable or provides poor accuracy.

**Parameters**:
- **pos** `[in]`: Position in NED navigation frame (meters)
- **quat** `[in]`: Quaternion describing rotation from navigation frame to body frame
- **posErr** `[in]`: 1-sigma spherical position error estimate (meters)
- **angErr** `[in]`: 1-sigma spherical angular error estimate (radians)
- **timeStamp_ms** `[in]`: System time when measurement was taken (milliseconds)
- **delay_ms** `[in]`: Average delay of external nav measurements relative to IMU (milliseconds)
- **resetTime_ms** `[in]`: System time of last position reset request (milliseconds)

**Returns**: void

**External Navigation Integration**:
- **Frame Convention**: NED navigation frame assumed (North-East-Down)
- **Error Modeling**: Position and angular uncertainties used for optimal fusion
- **Delay Compensation**: Automatic compensation for processing and communication delays
- **Reset Handling**: Supports external system resets and re-initialization

**Usage Example**:
```cpp
void process_visual_odometry() {
    // Get data from Visual-Inertial Odometry system
    VIO_System vio;
    VIO_Measurement vio_meas;
    
    if (vio.get_latest_measurement(vio_meas)) {
        // Convert VIO frame to NED if necessary
        Vector3f pos_ned = convert_vio_to_ned(vio_meas.position);
        Quaternion quat_ned = convert_vio_to_ned(vio_meas.orientation);
        
        // Estimate measurement uncertainties
        float pos_error = vio_meas.position_covariance.trace() / 3.0f;  // Average variance
        float ang_error = vio_meas.orientation_covariance.trace() / 3.0f;
        
        // Account for system-specific delays
        uint16_t vio_delay = 50;  // 50ms typical VIO processing delay
        
        // Send to EKF
        ekf2.writeExtNavData(pos_ned, quat_ned, pos_error, ang_error,
                            vio_meas.timestamp_ms, vio_delay, vio.last_reset_time());
        
        // Log external nav data
        Log_Write_EXTERNAL_NAV(pos_ned.x, pos_ned.y, pos_ned.z, pos_error);
        
        // Monitor external nav health
        if (pos_error > 0.5f) {
            gcs().send_text(MAV_SEVERITY_WARNING, "VIO uncertainty high: %.2f m", pos_error);
        }
    }
}
```

**Note**: External navigation can provide centimeter-level accuracy in appropriate environments
**Warning**: Ensure proper frame conversion and delay compensation for optimal performance

---

#### void writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms)
```cpp
void writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, 
                       uint16_t delay_ms);
```
**Brief**: Input external navigation system velocity measurements

**Details**: Provides velocity measurements from external navigation systems to enhance EKF velocity estimation. This is particularly useful when external systems can provide high-rate, accurate velocity estimates that complement or exceed GPS velocity accuracy.

**Parameters**:
- **vel** `[in]`: Velocity vector in NED frame (m/s)
- **err** `[in]`: 1-sigma velocity error estimate (m/s)
- **timeStamp_ms** `[in]`: System time when measurement was taken (milliseconds)
- **delay_ms** `[in]`: Average delay of external nav measurements relative to IMU (milliseconds)

**Returns**: void

**Velocity Integration**:
- **NED Frame**: Velocity in North-East-Down coordinates
- **Error Weighting**: Velocity uncertainty used for optimal sensor fusion
- **High Rate Support**: Can accept measurements at rates up to IMU frequency
- **Complementary**: Works alongside position measurements for complete navigation

**Usage Example**:
```cpp
void process_external_velocity() {
    ExternalNav ext_nav;
    if (ext_nav.velocity_available()) {
        Vector3f vel_ned = ext_nav.get_velocity_ned();
        float vel_error = ext_nav.get_velocity_error();
        
        // Send velocity to EKF
        ekf2.writeExtNavVelData(vel_ned, vel_error, 
                               ext_nav.get_timestamp(), ext_nav.get_delay());
        
        // Monitor velocity quality
        float vel_magnitude = vel_ned.length();
        if (vel_error / MAX(vel_magnitude, 1.0f) > 0.1f) {  // 10% relative error
            gcs().send_text(MAV_SEVERITY_INFO, "High external velocity error: %.2f m/s", vel_error);
        }
        
        Log_Write_EXT_VEL(vel_ned.x, vel_ned.y, vel_ned.z, vel_error);
    }
}
```

**Note**: High-quality external velocity improves navigation smoothness and accuracy
**Warning**: Inconsistent velocity measurements can degrade EKF performance

---

### Wind and Environmental Estimation

#### void getWind(Vector3f &wind) const
```cpp
void getWind(Vector3f &wind) const;
```
**Brief**: Get estimated wind velocity in North-East-Down coordinates

**Details**: Returns the current wind velocity estimate derived from the difference between ground velocity (GPS/visual navigation) and air velocity (airspeed sensor). Wind estimation is crucial for fixed-wing aircraft performance optimization and compensation.

**Parameters**:
- **wind** `[out]`: Wind velocity vector in NED frame (m/s)
  - **wind.x**: North wind component (positive = wind from south)
  - **wind.y**: East wind component (positive = wind from west)
  - **wind.z**: Down wind component (typically near zero, positive = downdraft)

**Returns**: void

**Wind Estimation Characteristics**:
- **Sensor Fusion**: Combines GPS ground track, airspeed sensor, and attitude
- **Adaptive Filtering**: Wind estimates adapt to changing conditions
- **Flight Phase Dependency**: More accurate during steady flight
- **Convergence Time**: Requires 10-30 seconds for accurate estimation

**Usage Example**:
```cpp
void wind_estimation_update() {
    Vector3f wind_ned;
    ekf2.getWind(wind_ned);
    
    // Calculate wind speed and direction
    float wind_speed = wind_ned.xy().length();
    float wind_direction = degrees(atan2f(-wind_ned.y, -wind_ned.x));  // Direction wind is FROM
    if (wind_direction < 0) wind_direction += 360.0f;
    
    // Use wind data for flight planning
    flight_planner.set_wind_estimate(wind_speed, wind_direction);
    
    // Log wind data
    Log_Write_WIND(wind_speed, wind_direction, wind_ned.z);
    
    // Provide wind information to pilot
    if (wind_speed > 10.0f) {  // Strong wind threshold
        gcs().send_text(MAV_SEVERITY_INFO, "Wind: %.1f m/s from %d°", 
                        wind_speed, (int)wind_direction);
    }
    
    // Adjust control parameters for wind
    if (wind_speed > strong_wind_threshold) {
        attitude_control.set_wind_compensation(true);
    }
}
```

**Note**: Wind estimates improve over time during flight and with maneuvering
**Warning**: Inaccurate wind estimates can affect flight performance and fuel efficiency

---

#### void getAccelZBias(float &zbias) const
```cpp
void getAccelZBias(float &zbias) const;
```
**Brief**: Get estimated Z-axis accelerometer bias correction

**Details**: Returns the estimated bias error in the Z-axis (Down) accelerometer measurement. This bias estimate is continuously updated by the EKF to account for accelerometer offset errors, temperature variations, and aging effects that affect vertical acceleration measurements.

**Parameters**:
- **zbias** `[out]`: Z-axis accelerometer bias estimate in m/s²

**Returns**: void

**Accelerometer Bias Characteristics**:
- **Continuous Estimation**: Updated throughout flight based on flight dynamics
- **Temperature Compensation**: Partially compensates for temperature-dependent bias
- **Gravity Calibration**: Helps maintain accurate vertical acceleration measurement
- **Convergence**: Typically converges within 1-2 minutes of flight

**Usage Example**:
```cpp
void accelerometer_monitoring() {
    float accel_z_bias;
    ekf2.getAccelZBias(accel_z_bias);
    
    // Monitor bias magnitude
    if (fabsf(accel_z_bias) > 2.0f) {  // 2 m/s² bias limit
        gcs().send_text(MAV_SEVERITY_WARNING, "High Z-accel bias: %.2f m/s²", accel_z_bias);
        
        // Consider accelerometer calibration
        if (fabsf(accel_z_bias) > 5.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Z-accel bias excessive - calibrate accelerometer");
        }
    }
    
    // Apply bias correction to raw measurements if needed
    float raw_accel_z = imu.get_accel().z;
    float corrected_accel_z = raw_accel_z - accel_z_bias;
    
    // Log bias data for analysis
    Log_Write_ACCEL_BIAS(accel_z_bias, raw_accel_z, corrected_accel_z);
}
```

**Note**: Z-accelerometer bias significantly affects altitude control accuracy
**Warning**: Large bias values indicate accelerometer calibration issues

---

### Magnetometer and Heading

#### void getMagNED(Vector3f &magNED) const
```cpp
void getMagNED(Vector3f &magNED) const;
```
**Brief**: Get earth magnetic field estimate in North-East-Down coordinates

**Details**: Returns the estimated Earth's magnetic field vector in NED coordinates based on the World Magnetic Model (WMM) and learned magnetic field variations. This estimate is used for magnetometer calibration, magnetic declination calculations, and detecting magnetic anomalies.

**Parameters**:
- **magNED** `[out]`: Earth magnetic field in NED frame (milligauss/1000)
  - **magNED.x**: North magnetic field component
  - **magNED.y**: East magnetic field component  
  - **magNED.z**: Down magnetic field component

**Returns**: void

**Magnetic Field Characteristics**:
- **Units**: Measurement units divided by 1000 (typically milligauss/1000)
- **WMM Reference**: Based on World Magnetic Model for location
- **Learning**: Continuously refined based on flight data
- **Anomaly Detection**: Deviation from expected field indicates interference

**Usage Example**:
```cpp
void magnetic_field_monitoring() {
    Vector3f earth_mag_ned;
    ekf2.getMagNED(earth_mag_ned);
    
    // Calculate total field strength
    float earth_field_strength = earth_mag_ned.length();
    
    // Expected field strength for location (from WMM)
    float expected_field = compass.get_expected_mag_field_strength();
    
    // Check for magnetic anomalies
    float field_error = fabsf(earth_field_strength - expected_field) / expected_field;
    if (field_error > 0.3f) {  // 30% deviation threshold
        gcs().send_text(MAV_SEVERITY_WARNING, 
                        "Magnetic anomaly detected: %.1f%% field deviation", 
                        field_error * 100.0f);
    }
    
    // Calculate magnetic inclination and declination
    float inclination = degrees(atan2f(-earth_mag_ned.z, 
                                      sqrtf(sq(earth_mag_ned.x) + sq(earth_mag_ned.y))));
    float declination = degrees(atan2f(earth_mag_ned.y, earth_mag_ned.x));
    
    Log_Write_MAG_EARTH(earth_mag_ned.x, earth_mag_ned.y, earth_mag_ned.z, 
                        inclination, declination);
}
```

**Note**: Earth magnetic field estimates improve over time with flight experience
**Warning**: Large deviations from expected field may indicate magnetic interference

---

#### void getMagXYZ(Vector3f &magXYZ) const
```cpp
void getMagXYZ(Vector3f &magXYZ) const;
```
**Brief**: Get body magnetic field estimate in vehicle body coordinates

**Details**: Returns the estimated magnetic field vector in vehicle body coordinates (X-forward, Y-right, Z-down). This represents the expected magnetic field measurement in the vehicle frame, useful for magnetometer validation and interference detection.

**Parameters**:
- **magXYZ** `[out]`: Body magnetic field in body frame (milligauss/1000)
  - **magXYZ.x**: Forward magnetic field component
  - **magXYZ.y**: Right magnetic field component
  - **magXYZ.z**: Down magnetic field component

**Returns**: void

**Body Frame Magnetic Field**:
- **Reference Frame**: Vehicle body coordinates (X=forward, Y=right, Z=down)
- **Interference Estimation**: Includes learned body-fixed magnetic interference
- **Calibration Aid**: Used for magnetometer offset and scaling calibration
- **Health Monitoring**: Comparison with actual measurements indicates sensor health

**Usage Example**:
```cpp
void magnetometer_validation() {
    Vector3f expected_mag_body;
    ekf2.getMagXYZ(expected_mag_body);
    
    // Get actual magnetometer reading
    Vector3f measured_mag = compass.get_field();
    
    // Calculate measurement innovation
    Vector3f mag_innovation = measured_mag - expected_mag_body;
    float innovation_magnitude = mag_innovation.length();
    
    // Monitor magnetometer health
    if (innovation_magnitude > mag_innovation_threshold) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                        "Magnetometer innovation high: %.1f mG", 
                        innovation_magnitude);
    }
    
    // Check individual axis health
    for (int i = 0; i < 3; i++) {
        if (fabsf(mag_innovation[i]) > single_axis_threshold) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                            "Mag axis %d innovation: %.1f mG", i, mag_innovation[i]);
        }
    }
    
    Log_Write_MAG_BODY(expected_mag_body.x, expected_mag_body.y, expected_mag_body.z,
                       measured_mag.x, measured_mag.y, measured_mag.z);
}
```

**Note**: Body magnetic field estimates account for learned vehicle magnetic signature
**Warning**: High innovations may indicate magnetometer failure or new magnetic interference

---

#### bool getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const
```cpp
bool getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const;
```
**Brief**: Get estimated magnetometer offset corrections for specified compass

**Details**: Returns the estimated hard-iron offset corrections for the specified magnetometer sensor. These offsets compensate for fixed magnetic fields in the vehicle that bias the magnetometer readings, such as ferrous materials in the airframe.

**Parameters**:
- **mag_idx** `[in]`: Magnetometer sensor index (0-based)
- **magOffsets** `[out]`: Magnetometer offset corrections (measurement units/1000)

**Returns**:
- **bool**: `true` if offset estimates are valid, `false` if invalid or unavailable

**Magnetometer Offset Estimation**:
- **Hard Iron Correction**: Compensates for constant magnetic bias
- **In-Flight Learning**: Continuously refined during maneuvering flight
- **Per-Sensor**: Individual offsets maintained for each magnetometer
- **Validation**: Offsets validated based on estimation confidence

**Usage Example**:
```cpp
void update_compass_offsets() {
    // Update offsets for all available magnetometers
    for (uint8_t mag_idx = 0; mag_idx < compass.get_count(); mag_idx++) {
        Vector3f learned_offsets;
        if (ekf2.getMagOffsets(mag_idx, learned_offsets)) {
            // Apply learned offsets to compass calibration
            compass.set_learned_offsets(mag_idx, learned_offsets);
            
            // Monitor offset magnitude
            float offset_magnitude = learned_offsets.length();
            if (offset_magnitude > large_offset_threshold) {
                gcs().send_text(MAV_SEVERITY_INFO, 
                                "Large mag %d offsets: %.1f mG", 
                                mag_idx, offset_magnitude);
            }
            
            Log_Write_MAG_OFFSETS(mag_idx, learned_offsets.x, 
                                 learned_offsets.y, learned_offsets.z);
        } else {
            // Offsets not yet valid
            gcs().send_text(MAV_SEVERITY_INFO, 
                            "Mag %d offsets not ready", mag_idx);
        }
    }
}
```

**Note**: Valid offset estimates require sufficient maneuvering during flight
**Warning**: Large offsets may indicate magnetometer mounting near ferrous materials

---

### Innovation and Diagnostic Data

#### bool getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const
```cpp
bool getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, 
                   float &tasInnov, float &yawInnov) const;
```
**Brief**: Get measurement innovations for filter health monitoring

**Details**: Returns the measurement innovations (prediction residuals) for key sensor measurements. Innovations represent the difference between predicted and actual sensor measurements, providing insight into filter health, sensor performance, and potential system faults.

**Parameters**:
- **velInnov** `[out]`: Velocity measurement innovations in NED frame (m/s)
- **posInnov** `[out]**: Position measurement innovations in NED frame (meters)
- **magInnov** `[out]`: Magnetometer measurement innovations in body frame (milligauss/1000)
- **tasInnov** `[out]`: True airspeed measurement innovation (m/s)
- **yawInnov** `[out]`: Yaw measurement innovation (radians)

**Returns**:
- **bool**: `true` if innovation data available, `false` if unavailable

**Innovation Characteristics**:
- **Prediction Residuals**: Difference between predicted and measured values
- **Health Indicators**: Large innovations indicate sensor problems or filter divergence
- **Filter Tuning**: Used to assess filter performance and tune parameters
- **Fault Detection**: Consistent innovations outside bounds indicate faults

**Usage Example**:
```cpp
void monitor_filter_innovations() {
    Vector3f vel_innov, pos_innov, mag_innov;
    float tas_innov, yaw_innov;
    
    if (ekf2.getInnovations(vel_innov, pos_innov, mag_innov, tas_innov, yaw_innov)) {
        // Monitor velocity innovations
        float vel_innov_mag = vel_innov.length();
        if (vel_innov_mag > vel_innovation_limit) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "High velocity innovation: %.2f m/s", vel_innov_mag);
        }
        
        // Monitor position innovations  
        float pos_innov_mag = pos_innov.length();
        if (pos_innov_mag > pos_innovation_limit) {
            gcs().send_text(MAV_SEVERITY_WARNING,
                            "High position innovation: %.2f m", pos_innov_mag);
        }
        
        // Monitor magnetometer innovations
        float mag_innov_mag = mag_innov.length();
        if (mag_innov_mag > mag_innovation_limit) {
            gcs().send_text(MAV_SEVERITY_WARNING,
                            "High magnetometer innovation: %.1f mG", mag_innov_mag);
        }
        
        // Monitor airspeed innovation
        if (fabsf(tas_innov) > tas_innovation_limit) {
            gcs().send_text(MAV_SEVERITY_WARNING,
                            "High airspeed innovation: %.1f m/s", tas_innov);
        }
        
        // Monitor yaw innovation
        if (fabsf(yaw_innov) > yaw_innovation_limit) {
            gcs().send_text(MAV_SEVERITY_WARNING,
                            "High yaw innovation: %.1f deg", degrees(yaw_innov));
        }
        
        Log_Write_INNOVATIONS(vel_innov, pos_innov, mag_innov, tas_innov, yaw_innov);
    }
}
```

**Note**: Innovations provide early warning of sensor failures and filter problems
**Warning**: Consistently high innovations indicate serious navigation system issues

---

#### bool getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const
```cpp
bool getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, 
                 float &tasVar, Vector2f &offset) const;
```
**Brief**: Get innovation consistency test ratios for measurement validation

**Details**: Returns the normalized innovation consistency test ratios for different measurement types. These ratios indicate how well measurements agree with filter predictions, with values near 1.0 indicating good consistency and values >> 1.0 indicating poor agreement or potential sensor faults.

**Parameters**:
- **velVar** `[out]`: Velocity innovation test ratio
- **posVar** `[out]`: Position innovation test ratio  
- **hgtVar** `[out]`: Height innovation test ratio
- **magVar** `[out]`: Magnetometer innovation test ratios (X, Y, Z axes)
- **tasVar** `[out]`: True airspeed innovation test ratio
- **offset** `[out]`: Position measurement offset (meters)

**Returns**:
- **bool**: `true` if variance data available, `false` if unavailable

**Innovation Test Ratios**:
- **Healthy Range**: 0.1 to 1.5 for normal operation
- **Warning Threshold**: > 2.0 indicates potential problems
- **Fault Threshold**: > 5.0 indicates likely sensor fault
- **Normalized**: Ratio of innovation to expected innovation standard deviation

**Usage Example**:
```cpp
void monitor_innovation_consistency() {
    float vel_var, pos_var, hgt_var, tas_var;
    Vector3f mag_var;
    Vector2f pos_offset;
    
    if (ekf2.getVariances(vel_var, pos_var, hgt_var, mag_var, tas_var, pos_offset)) {
        // Monitor each measurement type
        struct {
            float ratio;
            const char* name;
            float warning_threshold;
            float fault_threshold;
        } checks[] = {
            {vel_var, "Velocity", 2.0f, 5.0f},
            {pos_var, "Position", 2.0f, 5.0f}, 
            {hgt_var, "Height", 2.0f, 5.0f},
            {tas_var, "Airspeed", 2.0f, 5.0f}
        };
        
        for (auto& check : checks) {
            if (check.ratio > check.fault_threshold) {
                gcs().send_text(MAV_SEVERITY_ERROR,
                                "%s innovation fault: %.1f", check.name, check.ratio);
            } else if (check.ratio > check.warning_threshold) {
                gcs().send_text(MAV_SEVERITY_WARNING,
                                "%s innovation warning: %.1f", check.name, check.ratio);
            }
        }
        
        // Monitor magnetometer axes individually
        const char* mag_axes[] = {"X", "Y", "Z"};
        for (int i = 0; i < 3; i++) {
            if (mag_var[i] > 5.0f) {
                gcs().send_text(MAV_SEVERITY_ERROR,
                                "Mag %s innovation fault: %.1f", mag_axes[i], mag_var[i]);
            } else if (mag_var[i] > 2.0f) {
                gcs().send_text(MAV_SEVERITY_WARNING,
                                "Mag %s innovation warning: %.1f", mag_axes[i], mag_var[i]);
            }
        }
        
        Log_Write_VARIANCES(vel_var, pos_var, hgt_var, mag_var, tas_var);
    }
}
```

**Note**: Innovation test ratios are key indicators of measurement quality and filter health
**Warning**: High test ratios often precede navigation failures - monitor closely

---

### Filter Status and Health

#### void getFilterFaults(uint16_t &faults) const
```cpp
void getFilterFaults(uint16_t &faults) const;
```
**Brief**: Get filter fault status as bitmask for diagnostic purposes

**Details**: Returns a bitmask indicating various filter fault conditions including numerical problems, sensor fusion issues, and initialization failures. Each bit represents a specific fault type, enabling detailed diagnostic reporting and fault isolation.

**Parameters**:
- **faults** `[out]`: Fault status bitmask with following bit definitions:
  - **Bit 0**: Quaternions are NaN (attitude estimation failure)
  - **Bit 1**: Velocities are NaN (velocity estimation failure)  
  - **Bit 2**: Badly conditioned X magnetometer fusion
  - **Bit 3**: Badly conditioned Y magnetometer fusion
  - **Bit 4**: Badly conditioned Z magnetometer fusion
  - **Bit 5**: Badly conditioned airspeed fusion
  - **Bit 6**: Badly conditioned synthetic sideslip fusion
  - **Bit 7**: Filter is not initialized

**Returns**: void

**Fault Detection**:
- **Numerical Faults**: NaN values indicate computational problems
- **Conditioning**: Poor matrix conditioning indicates sensor or filter problems
- **Initialization**: Filter not ready for navigation use
- **Sensor-Specific**: Individual sensor fusion problems identified

**Usage Example**:
```cpp
void diagnose_filter_faults() {
    uint16_t fault_flags;
    ekf2.getFilterFaults(fault_flags);
    
    if (fault_flags != 0) {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 faults detected: 0x%04X", fault_flags);
        
        // Diagnose specific faults
        if (fault_flags & (1<<0)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF2: Quaternion NaN fault");
        }
        if (fault_flags & (1<<1)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF2: Velocity NaN fault");
        }
        if (fault_flags & (1<<2)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2: Mag X fusion fault");
        }
        if (fault_flags & (1<<3)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2: Mag Y fusion fault");
        }
        if (fault_flags & (1<<4)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2: Mag Z fusion fault");
        }
        if (fault_flags & (1<<5)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2: Airspeed fusion fault");
        }
        if (fault_flags & (1<<6)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2: Sideslip fusion fault");
        }
        if (fault_flags & (1<<7)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2: Not initialized");
        }
        
        // Log fault status for analysis
        Log_Write_EKF_FAULTS(fault_flags);
        
        // Consider emergency actions for critical faults
        if (fault_flags & 0x03) {  // NaN in attitude or velocity
            trigger_ekf_failsafe();
        }
    }
}
```

**Note**: Non-zero fault flags indicate serious problems requiring immediate attention
**Warning**: NaN faults are critical and may require EKF reset or failsafe action

---

#### void getFilterGpsStatus(nav_gps_status &faults) const
```cpp
void getFilterGpsStatus(nav_gps_status &faults) const;
```
**Brief**: Get GPS quality assessment and validation status

**Details**: Returns detailed GPS health and quality metrics as assessed by the EKF, including signal quality, consistency checks, and validation against other navigation sensors. This provides more detailed GPS diagnostics than simple GPS receiver status.

**Parameters**:
- **faults** `[out]`: GPS status structure containing quality metrics and fault flags

**Returns**: void

**GPS Quality Assessment**:
- **Signal Quality**: Number of satellites, HDOP, signal strength
- **Consistency Checks**: GPS vs. IMU velocity/position consistency
- **Innovation Monitoring**: GPS measurement innovation analysis
- **Fault Detection**: GPS glitch detection and validation

**Usage Example**:
```cpp
void monitor_gps_quality() {
    nav_gps_status gps_status;
    ekf2.getFilterGpsStatus(gps_status);
    
    // Report GPS health metrics
    gcs().send_text(MAV_SEVERITY_INFO, "GPS Quality: Sats=%d, HDOP=%.1f", 
                    gps_status.num_sats, gps_status.hdop);
    
    // Check for GPS issues
    if (gps_status.num_sats < 6) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Low GPS satellite count: %d", 
                        gps_status.num_sats);
    }
    
    if (gps_status.hdop > 2.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Poor GPS HDOP: %.1f", 
                        gps_status.hdop);
    }
    
    // Monitor GPS innovation
    if (gps_status.pos_innovation > 5.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS position innovation high: %.1f m",
                        gps_status.pos_innovation);
    }
    
    if (gps_status.vel_innovation > 2.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS velocity innovation high: %.1f m/s",
                        gps_status.vel_innovation);
    }
    
    Log_Write_GPS_STATUS(gps_status);
}
```

**Note**: EKF GPS status provides more sophisticated assessment than raw GPS metrics
**Warning**: GPS status degradation may precede navigation problems

---

#### void getFilterStatus(nav_filter_status &status) const
```cpp
void getFilterStatus(nav_filter_status &status) const;
```
**Brief**: Get comprehensive filter status including output validity and operational mode

**Details**: Returns detailed filter status information including which outputs are valid for flight control use, current operational mode, sensor utilization status, and special operating conditions. This is the primary method for determining navigation system readiness.

**Parameters**:
- **status** `[out]`: Filter status structure containing:
  - **flags.attitude**: Attitude estimate valid for control
  - **flags.horiz_vel**: Horizontal velocity valid for control
  - **flags.vert_vel**: Vertical velocity valid for control
  - **flags.horiz_pos_rel**: Relative horizontal position valid
  - **flags.horiz_pos_abs**: Absolute horizontal position valid
  - **flags.vert_pos**: Vertical position valid for control
  - **flags.terrain_alt**: Terrain relative altitude valid
  - **flags.const_pos_mode**: Using constant position mode
  - **flags.pred_horiz_pos_rel**: Predicted relative position valid
  - **flags.pred_horiz_pos_abs**: Predicted absolute position valid
  - **flags.takeoff_detected**: Vehicle takeoff detected
  - **flags.touchdown_detected**: Vehicle touchdown detected
  - **flags.using_gps**: GPS measurements being used
  - **flags.gps_glitching**: GPS glitch detected
  - **flags.gps_quality_good**: GPS quality acceptable
  - **flags.initalized**: Filter initialization complete

**Returns**: void

**Usage Example**:
```cpp
bool check_navigation_ready() {
    nav_filter_status filter_status;
    ekf2.getFilterStatus(filter_status);
    
    // Check basic navigation readiness
    if (!filter_status.flags.initalized) {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 not initialized");
        return false;
    }
    
    if (!filter_status.flags.attitude) {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 attitude not valid");
        return false;
    }
    
    // Check position requirements based on flight mode
    if (requires_absolute_position()) {
        if (!filter_status.flags.horiz_pos_abs) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 absolute position not valid");
            return false;
        }
    } else if (requires_relative_position()) {
        if (!filter_status.flags.horiz_pos_rel) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 relative position not valid");
            return false;
        }
    }
    
    // Check velocity requirements
    if (requires_velocity_control()) {
        if (!filter_status.flags.horiz_vel || !filter_status.flags.vert_vel) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 velocity not valid");
            return false;
        }
    }
    
    // Monitor GPS health
    if (filter_status.flags.gps_glitching) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS glitch detected");
    }
    
    if (!filter_status.flags.gps_quality_good && filter_status.flags.using_gps) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Poor GPS quality");
    }
    
    // Log comprehensive status
    Log_Write_FILTER_STATUS(filter_status);
    
    return true;
}
```

**Note**: Filter status flags determine which navigation modes are safe to use
**Warning**: Using invalid navigation outputs can cause loss of vehicle control

---

### Reset and Recovery Functions

#### uint32_t getLastYawResetAngle(float &yawAngDelta)
```cpp
uint32_t getLastYawResetAngle(float &yawAngDelta);
```
**Brief**: Get information about the most recent yaw angle reset event

**Details**: Returns the timing and magnitude of the last yaw angle reset performed by the EKF. Yaw resets occur when the filter detects significant heading errors and performs a discrete correction to improve navigation accuracy. This information is crucial for control systems that need to account for sudden heading changes.

**Parameters**:
- **yawAngDelta** `[out]`: Yaw angle change due to reset (radians, positive = clockwise)

**Returns**:
- **uint32_t**: Timestamp of last yaw reset in milliseconds, or 0 if no reset has occurred

**Yaw Reset Causes**:
- **Magnetometer recalibration**: New compass calibration data
- **GPS heading validation**: GPS course vs. magnetometer heading mismatch
- **External navigation**: Integration of external heading references
- **Magnetic anomaly detection**: Recovery from magnetic interference

**Usage Example**:
```cpp
void handle_yaw_reset_events() {
    static uint32_t last_yaw_reset_time = 0;
    float yaw_delta;
    
    uint32_t reset_time = ekf2.getLastYawResetAngle(yaw_delta);
    
    if (reset_time != last_yaw_reset_time && reset_time != 0) {
        // New yaw reset detected
        last_yaw_reset_time = reset_time;
        
        float yaw_delta_deg = degrees(yaw_delta);
        gcs().send_text(MAV_SEVERITY_INFO, "EKF2 yaw reset: %.1f deg at %u ms", 
                        yaw_delta_deg, reset_time);
        
        // Notify control systems of heading change
        attitude_control.handle_yaw_reset(yaw_delta);
        
        // Update navigation references if needed
        if (auto_mode.is_active()) {
            wp_nav.handle_yaw_reset(yaw_delta);
        }
        
        // Log reset event
        Log_Write_YAW_RESET(reset_time, yaw_delta_deg);
        
        // Large resets may indicate system problems
        if (fabsf(yaw_delta_deg) > 30.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Large yaw reset - check compass");
        }
    }
}
```

**Note**: Yaw resets are normal during initialization but may indicate problems during flight
**Warning**: Large or frequent yaw resets suggest magnetometer or GPS issues

---

#### uint32_t getLastPosNorthEastReset(Vector2f &posDelta)
```cpp
uint32_t getLastPosNorthEastReset(Vector2f &posDelta);
```
**Brief**: Get information about the most recent North-East position reset event

**Details**: Returns the timing and magnitude of the last horizontal position reset performed by the EKF. Position resets occur when the filter detects significant position errors and performs a discrete correction, typically due to GPS acquisition, external navigation system integration, or recovery from navigation sensor failures.

**Parameters**:
- **posDelta** `[out]`: North-East position change due to reset (meters)
  - **posDelta.x**: North position change (positive = north shift)
  - **posDelta.y**: East position change (positive = east shift)

**Returns**:
- **uint32_t**: Timestamp of last position reset in milliseconds, or 0 if no reset has occurred

**Position Reset Triggers**:
- **GPS acquisition**: First GPS fix or GPS recovery after loss
- **External navigation**: Integration of visual odometry or motion capture
- **Sensor fusion**: Correction of accumulated drift from dead reckoning
- **Reference frame changes**: Origin updates or coordinate system switches

**Usage Example**:
```cpp
void handle_position_reset_events() {
    static uint32_t last_pos_reset_time = 0;
    Vector2f pos_delta;
    
    uint32_t reset_time = ekf2.getLastPosNorthEastReset(pos_delta);
    
    if (reset_time != last_pos_reset_time && reset_time != 0) {
        // New position reset detected
        last_pos_reset_time = reset_time;
        
        float pos_delta_magnitude = pos_delta.length();
        gcs().send_text(MAV_SEVERITY_INFO, "EKF2 position reset: %.1f m at %u ms",
                        pos_delta_magnitude, reset_time);
        
        // Notify position controllers
        position_control.handle_position_reset(pos_delta);
        
        // Update waypoint navigation if active
        if (auto_mode.is_active()) {
            wp_nav.handle_position_reset(pos_delta);
            mission.handle_position_reset(pos_delta);
        }
        
        // Update position-based features
        fence.handle_position_reset(pos_delta);
        rally.handle_position_reset(pos_delta);
        
        // Log reset event
        Log_Write_POS_RESET(reset_time, pos_delta.x, pos_delta.y, pos_delta_magnitude);
        
        // Large resets may indicate navigation problems
        if (pos_delta_magnitude > 50.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "Large position reset - check navigation sensors");
        }
    }
}
```

**Note**: Position resets are normal during GPS acquisition but should be infrequent during flight
**Warning**: Large or unexpected position resets may indicate serious navigation problems

---

#### bool resetHeightDatum(void)
```cpp
bool resetHeightDatum(void);
```
**Brief**: Reset barometric height datum to current altitude

**Details**: Resets the barometric pressure reference so that the barometer reads zero at the current height, while adjusting the EKF origin height to maintain consistency. This is useful for eliminating barometric drift or setting a new height reference during flight operations.

**Parameters**: None

**Returns**:
- **bool**: `true` if height datum reset was performed, `false` if reset not possible or not performed

**Height Datum Reset Process**:
- **Barometer Recalibration**: Sets current barometric reading as zero reference
- **EKF Height Reset**: Resets EKF height state to zero
- **Origin Adjustment**: Adjusts EKF origin height to maintain global consistency
- **Rangefinder Exception**: No reset performed when using rangefinder as primary height source

**Usage Example**:
```cpp
void handle_barometer_reset_request() {
    // Typically called during takeoff or when barometric drift is detected
    if (ekf2.resetHeightDatum()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Barometric height datum reset successfully");
        
        // Log the reset event
        Location origin;
        if (ekf2.getOriginLLH(origin)) {
            Log_Write_HEIGHT_RESET(origin.alt, AP_HAL::millis());
        }
        
        // Notify altitude control systems
        altitude_control.handle_height_reset();
        
        // Reset any altitude-based mission items
        mission.handle_height_reset();
        
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Height datum reset failed");
        
        // Check why reset failed
        nav_filter_status status;
        ekf2.getFilterStatus(status);
        
        if (!status.flags.vert_pos) {
            gcs().send_text(MAV_SEVERITY_INFO, "Reset failed: vertical position not valid");
        }
        
        // May be using rangefinder as primary height source
        float hagl;
        if (ekf2.getHAGL(hagl)) {
            gcs().send_text(MAV_SEVERITY_INFO, "Using rangefinder height: %.1f m", hagl);
        }
    }
}
```

**Note**: Height datum reset is most effective when performed during stable hover or level flight
**Warning**: Do not reset height datum during critical flight phases or dynamic maneuvers

---

### Control Limits and Constraints

#### void getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const
```cpp
void getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const;
```
**Brief**: Get EKF-recommended control limits for optical flow navigation

**Details**: Returns control system limits and gain scaling factors recommended by the EKF when operating in optical flow navigation mode. These limits help maintain navigation accuracy by preventing the vehicle from exceeding the optical flow sensor's operational envelope.

**Parameters**:
- **ekfGndSpdLimit** `[out]`: Maximum recommended ground speed for optical flow navigation (m/s)
- **ekfNavVelGainScaler** `[out]`: Velocity gain scaling factor to compensate for height-dependent noise

**Returns**: void

**Optical Flow Limitations**:
- **Speed Limits**: Flow sensors have maximum trackable velocity based on resolution and frame rate
- **Height Dependency**: Flow accuracy decreases with altitude above ground
- **Gain Scaling**: Control gains should be reduced at higher altitudes to maintain stability
- **Environmental Factors**: Lighting conditions and surface texture affect limits

**Usage Example**:
```cpp
void update_optical_flow_control_limits() {
    // Only apply limits when using optical flow navigation
    nav_filter_status status;
    ekf2.getFilterStatus(status);
    
    if (status.flags.using_optical_flow) {
        float ground_speed_limit, velocity_gain_scaler;
        ekf2.getEkfControlLimits(ground_speed_limit, velocity_gain_scaler);
        
        // Apply speed limits to control system
        position_control.set_max_speed_xy(ground_speed_limit);
        
        // Scale velocity control gains based on height
        float current_gains = position_control.get_vel_xy_pid().kP();
        float scaled_gains = current_gains * velocity_gain_scaler;
        position_control.set_vel_xy_pid_gains(scaled_gains);
        
        // Inform pilot of speed limitations
        if (ground_speed_limit < 5.0f) {
            gcs().send_text(MAV_SEVERITY_INFO, "Optical flow speed limit: %.1f m/s", 
                            ground_speed_limit);
        }
        
        // Log control limits
        Log_Write_FLOW_LIMITS(ground_speed_limit, velocity_gain_scaler);
        
        // Monitor altitude for flow performance
        float hagl;
        if (ekf2.getHAGL(hagl) && hagl > 15.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "High altitude for optical flow: %.1f m", hagl);
        }
    }
}
```

**Note**: Control limits are essential for stable optical flow navigation
**Warning**: Exceeding flow sensor limits can cause navigation divergence

---

#### bool getHeightControlLimit(float &height) const
```cpp
bool getHeightControlLimit(float &height) const;
```
**Brief**: Get maximum height limit for optical flow navigation safety

**Details**: Returns the maximum height above ground level that should be observed by control loops when using optical flow navigation. This limit ensures the vehicle remains within the operational envelope of the optical flow sensor and maintains navigation accuracy.

**Parameters**:
- **height** `[out]`: Maximum recommended height above ground level (meters)

**Returns**:
- **bool**: `true` if height limiting is required, `false` if no limit needed

**Height Limiting Factors**:
- **Rangefinder Range**: 70% of maximum rangefinder distance minus safety margin
- **Flow Sensor Performance**: Optical flow accuracy degrades with altitude
- **Terrain Compensation**: Adjusts for difference between terrain and EKF origin
- **Safety Margins**: Conservative limits to prevent navigation loss

**Usage Example**:
```cpp
void apply_optical_flow_height_limits() {
    float max_height;
    if (ekf2.getHeightControlLimit(max_height)) {
        // Apply height limit to control systems
        altitude_control.set_max_altitude(max_height);
        
        // Check current altitude against limit
        float current_hagl;
        if (ekf2.getHAGL(current_hagl)) {
            if (current_hagl > max_height) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                                "Above optical flow height limit: %.1f > %.1f m", 
                                current_hagl, max_height);
                
                // Initiate descent if too high
                if (current_hagl > max_height + 2.0f) {  // 2m hysteresis
                    guided_mode.set_altitude_target(max_height - 1.0f);
                    gcs().send_text(MAV_SEVERITY_INFO, "Auto descent to %.1f m", max_height - 1.0f);
                }
            }
        }
        
        // Inform mission planning system
        mission.set_height_limit(max_height);
        
        // Log height limit
        Log_Write_HEIGHT_LIMIT(max_height, current_hagl);
        
    } else {
        // No height limiting required - GPS or other navigation active
        altitude_control.clear_max_altitude();
    }
}
```

**Note**: Height limits are critical for maintaining optical flow navigation performance
**Warning**: Exceeding height limits may result in loss of position control

---

## NavEKF2_core Backend Class

The NavEKF2_core class implements the detailed Extended Kalman Filter algorithms and provides low-level access to filter states and operations. This class is typically used internally by the NavEKF2 frontend, but provides additional diagnostic and advanced control interfaces.

### Core Lifecycle and Health

#### bool InitialiseFilterBootstrap(void)
```cpp
bool InitialiseFilterBootstrap(void);
```
**Brief**: Initialize filter states from current sensor readings

**Details**: Performs initial state estimation from accelerometer and magnetometer readings when the vehicle is stationary. This bootstrap initialization establishes initial attitude estimates and prepares the filter for operation. Should only be called when the vehicle is static to ensure accurate initial conditions.

**Parameters**: None

**Returns**:
- **bool**: `true` if initialization successful, `false` if failed

**Initialization Requirements**:
- **Vehicle Static**: No motion during initialization period
- **Sensor Stability**: Accelerometer and magnetometer readings must be stable
- **Gravity Vector**: Accelerometer must measure approximately 1G
- **Magnetic Field**: Magnetometer must detect reasonable magnetic field strength

**Usage Example**:
```cpp
bool initialize_ekf_core(NavEKF2_core* core) {
    // Ensure vehicle is static before initialization
    if (!vehicle_is_stationary()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Vehicle must be stationary for EKF init");
        return false;
    }
    
    // Attempt filter bootstrap
    if (core->InitialiseFilterBootstrap()) {
        gcs().send_text(MAV_SEVERITY_INFO, "EKF2 core initialized successfully");
        
        // Verify initial attitude is reasonable
        Vector3f initial_attitude;
        core->getEulerAngles(initial_attitude);
        
        float roll_deg = degrees(initial_attitude.x);
        float pitch_deg = degrees(initial_attitude.y);
        
        if (fabsf(roll_deg) > 45.0f || fabsf(pitch_deg) > 45.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "Extreme initial attitude: R%.1f P%.1f", roll_deg, pitch_deg);
        }
        
        return true;
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 core initialization failed");
        
        // Check sensor health
        Vector3f accel = imu.get_accel();
        Vector3f mag = compass.get_field();
        
        float accel_magnitude = accel.length();
        if (fabsf(accel_magnitude - GRAVITY_MSS) > 2.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Invalid accel magnitude: %.1f", accel_magnitude);
        }
        
        if (mag.length() < 100.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Weak magnetic field: %.1f", mag.length());
        }
        
        return false;
    }
}
```

**Note**: Bootstrap initialization requires stable sensor readings and stationary vehicle
**Warning**: Initialization during motion will result in incorrect initial attitude estimates

---

#### void UpdateFilter(bool predict)
```cpp
void UpdateFilter(bool predict);
```
**Brief**: Update core EKF states with sensor measurements and predictions

**Details**: Performs one complete filter update cycle including state prediction (when predict=true) and measurement updates. This method implements the core Extended Kalman Filter prediction and correction steps, managing sensor fusion timing and innovation processing.

**Parameters**:
- **predict** `[in]`: `true` to run prediction step, `false` for measurement-only update

**Returns**: void

**Filter Update Process**:
- **Prediction Step**: Projects state forward using IMU measurements
- **Measurement Updates**: Incorporates GPS, magnetometer, barometer, and other sensor data
- **Covariance Update**: Updates state uncertainty estimates
- **Innovation Monitoring**: Calculates and validates measurement residuals

**Usage Example**:
```cpp
void core_filter_update_cycle(NavEKF2_core* core) {
    static uint32_t last_prediction_time = 0;
    uint32_t current_time = AP_HAL::millis();
    
    // Determine if prediction step should run (typically every 2.5ms)
    bool run_prediction = (current_time - last_prediction_time) >= 3;
    
    if (run_prediction) {
        last_prediction_time = current_time;
    }
    
    // Update the filter
    core->UpdateFilter(run_prediction);
    
    // Monitor filter health after update
    if (!core->healthy()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF2 core unhealthy after update");
        
        // Get detailed fault information
        uint16_t faults;
        core->getFilterFaults(faults);
        if (faults != 0) {
            gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 core faults: 0x%04X", faults);
        }
    }
    
    // Log performance metrics
    uint8_t frames_since_predict = core->getFramesSincePredict();
    if (frames_since_predict > 5) {
        gcs().send_text(MAV_SEVERITY_INFO, "Frames since predict: %u", frames_since_predict);
    }
}
```

**Note**: Prediction step should run at regular intervals for optimal performance
**Warning**: Irregular update timing can degrade filter accuracy and stability

---

#### ftype errorScore(void) const
```cpp
ftype errorScore(void) const;
```
**Brief**: Calculate consolidated error score for core selection

**Details**: Returns a numerical score representing the overall health and accuracy of this EKF core. Lower scores indicate better performance. This score is used by the frontend to select the primary core among multiple running instances.

**Parameters**: None

**Returns**:
- **ftype**: Error score (lower = better, typical range 0.0-10.0)

**Error Score Components**:
- **Innovation Consistency**: GPS velocity and position test ratios
- **Altitude Performance**: Height innovation test ratio
- **Attitude Accuracy**: Tilt error estimates
- **Alignment Status**: Completion of tilt and yaw alignment

**Usage Example**:
```cpp
void evaluate_core_performance() {
    // Compare error scores across multiple cores
    float best_score = INFINITY;
    int best_core_index = -1;
    
    for (int i = 0; i < num_cores; i++) {
        NavEKF2_core* core = get_core(i);
        if (core && core->healthy()) {
            float score = core->errorScore();
            
            gcs().send_text(MAV_SEVERITY_INFO, "Core %d error score: %.2f", i, score);
            
            if (score < best_score) {
                best_score = score;
                best_core_index = i;
            }
            
            // Log individual core performance
            Log_Write_CORE_SCORE(i, score);
        }
    }
    
    if (best_core_index >= 0) {
        gcs().send_text(MAV_SEVERITY_INFO, "Best performing core: %d (score %.2f)", 
                        best_core_index, best_score);
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "No healthy EKF cores available");
    }
}
```

**Note**: Error scores should be compared relative to other cores, not absolute thresholds
**Warning**: All cores having high error scores indicates systemic navigation problems

---

### Advanced Diagnostic Methods

#### bool getRangeBeaconDebug(uint8_t &ID, float &rng, float &innov, float &innovVar, float &testRatio, Vector3f &beaconPosNED, float &offsetHigh, float &offsetLow)
```cpp
bool getRangeBeaconDebug(uint8_t &ID, float &rng, float &innov, float &innovVar, 
                        float &testRatio, Vector3f &beaconPosNED, 
                        float &offsetHigh, float &offsetLow);
```
**Brief**: Get detailed debugging information for range beacon fusion

**Details**: Returns comprehensive diagnostic data for range beacon measurements, including innovation analysis, test ratios, and beacon position estimates. This information is essential for debugging range beacon navigation systems and optimizing beacon placement.

**Parameters**:
- **ID** `[out]`: Beacon identifier being processed
- **rng** `[out]`: Measured range to beacon (meters)
- **innov** `[out]`: Range innovation (measurement - prediction) (meters)
- **innovVar** `[out]`: Innovation variance estimate (meters²)
- **testRatio** `[out]`: Innovation consistency test ratio
- **beaconPosNED** `[out]`: Beacon position in NED coordinates (meters)
- **offsetHigh** `[out]`: High-side range offset estimate (meters)
- **offsetLow** `[out]`: Low-side range offset estimate (meters)

**Returns**:
- **bool**: `true` if range beacon debug data available, `false` if unavailable

**Usage Example**:
```cpp
void debug_range_beacon_system() {
    uint8_t beacon_id;
    float range, innovation, innovation_var, test_ratio;
    Vector3f beacon_pos;
    float offset_high, offset_low;
    
    if (core->getRangeBeaconDebug(beacon_id, range, innovation, innovation_var, 
                                 test_ratio, beacon_pos, offset_high, offset_low)) {
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                        "Beacon %d: range=%.1fm, innov=%.2fm, test=%.1f", 
                        beacon_id, range, innovation, test_ratio);
        
        // Monitor innovation consistency
        if (test_ratio > 5.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "Beacon %d poor consistency: %.1f", beacon_id, test_ratio);
        }
        
        // Check beacon position estimates
        float beacon_distance = beacon_pos.length();
        if (beacon_distance > 1000.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "Beacon %d very far: %.0fm", beacon_id, beacon_distance);
        }
        
        // Monitor range offsets
        if (fabsf(offset_high - offset_low) > 5.0f) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                            "Beacon %d offset spread: %.1fm", 
                            beacon_id, fabsf(offset_high - offset_low));
        }
        
        // Log detailed beacon data
        Log_Write_BEACON_DEBUG(beacon_id, range, innovation, test_ratio, 
                              beacon_pos, offset_high, offset_low);
    }
}
```

**Note**: Range beacon debugging requires active beacon measurements
**Warning**: Poor beacon geometry or placement can cause large innovations and test ratios

---

#### uint8_t getFramesSincePredict(void) const
```cpp
uint8_t getFramesSincePredict(void) const;
```
**Brief**: Get number of frames since last prediction step for load balancing

**Details**: Returns the number of IMU frames that have passed since this core last performed a prediction step. This information is used by the frontend to distribute computational load across multiple cores and ensure balanced processing.

**Parameters**: None

**Returns**:
- **uint8_t**: Number of frames since last prediction (typically 0-10)

**Load Balancing Usage**:
- **Computational Distribution**: Spread prediction load across multiple cores
- **Performance Monitoring**: Detect cores falling behind in processing
- **Scheduling Optimization**: Optimize prediction timing for best performance
- **Resource Management**: Balance CPU usage across EKF instances

**Usage Example**:
```cpp
void balance_core_processing_load() {
    // Find core with longest time since prediction
    uint8_t max_frames = 0;
    int next_core_to_predict = -1;
    
    for (int i = 0; i < num_active_cores; i++) {
        NavEKF2_core* core = get_core(i);
        if (core && core->healthy()) {
            uint8_t frames_since = core->getFramesSincePredict();
            
            if (frames_since > max_frames) {
                max_frames = frames_since;
                next_core_to_predict = i;
            }
            
            // Monitor for cores falling behind
            if (frames_since > 10) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                                "Core %d behind: %u frames since predict", i, frames_since);
            }
        }
    }
    
    // Schedule next prediction for core that needs it most
    if (next_core_to_predict >= 0 && max_frames >= 3) {
        schedule_core_prediction(next_core_to_predict);
        gcs().send_text(MAV_SEVERITY_DEBUG, 
                        "Scheduling prediction for core %d (%u frames)", 
                        next_core_to_predict, max_frames);
    }
    
    // Log load balancing metrics
    Log_Write_CORE_LOAD_BALANCE(next_core_to_predict, max_frames);
}
```

**Note**: Frame counts help optimize prediction scheduling across multiple cores
**Warning**: Cores consistently falling behind may indicate performance problems

---

### Alignment Status Methods

#### bool have_aligned_tilt(void) const
```cpp
bool have_aligned_tilt(void) const;
```
**Brief**: Check if tilt alignment has completed successfully

**Details**: Returns whether the EKF has successfully completed tilt alignment, which involves estimating the roll and pitch angles relative to the gravity vector. Tilt alignment is typically the first step in EKF initialization and must complete before reliable attitude estimates are available.

**Parameters**: None

**Returns**:
- **bool**: `true` if tilt alignment complete, `false` if still aligning

**Tilt Alignment Process**:
- **Gravity Vector Estimation**: Uses accelerometer to determine down direction
- **Convergence Criteria**: Sufficient data and stability required
- **Prerequisites**: Requires stable accelerometer readings
- **Timeline**: Typically completes within 1-5 seconds

**Usage Example**:
```cpp
void monitor_ekf_alignment_progress() {
    bool tilt_aligned = core->have_aligned_tilt();
    bool yaw_aligned = core->have_aligned_yaw();
    
    // Report alignment status
    if (!tilt_aligned) {
        gcs().send_text(MAV_SEVERITY_INFO, "EKF2 core: Tilt alignment in progress");
        
        // Check for alignment problems
        Vector3f accel = imu.get_accel();
        float accel_magnitude = accel.length();
        
        if (fabsf(accel_magnitude - GRAVITY_MSS) > 3.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "Poor accel for tilt alignment: %.1f m/s²", accel_magnitude);
        }
        
    } else if (!yaw_aligned) {
        gcs().send_text(MAV_SEVERITY_INFO, "EKF2 core: Yaw alignment in progress");
        
    } else {
        gcs().send_text(MAV_SEVERITY_INFO, "EKF2 core: Full alignment complete");
    }
    
    // Prevent use of attitude before tilt alignment
    if (!tilt_aligned && attitude_control.is_active()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Attitude control before tilt alignment");
        attitude_control.disable();
    }
    
    // Log alignment status
    Log_Write_ALIGNMENT_STATUS(tilt_aligned, yaw_aligned);
}
```

**Note**: Tilt alignment must complete before attitude estimates are reliable
**Warning**: Using attitude estimates before tilt alignment can cause control instability

---

#### bool have_aligned_yaw(void) const
```cpp
bool have_aligned_yaw(void) const;
```
**Brief**: Check if yaw alignment has completed successfully

**Details**: Returns whether the EKF has successfully completed yaw alignment, which involves determining the heading reference using magnetometer and/or GPS course data. Yaw alignment is the final step in EKF initialization and is required for full navigation capability.

**Parameters**: None

**Returns**:
- **bool**: `true` if yaw alignment complete, `false` if still aligning

**Yaw Alignment Methods**:
- **Magnetometer**: Primary method using compass and magnetic declination
- **GPS Course**: Secondary method using GPS velocity direction
- **External Reference**: External navigation system heading input
- **Convergence**: Requires consistent heading references and vehicle motion

**Usage Example**:
```cpp
void check_yaw_alignment_readiness() {
    bool yaw_aligned = core->have_aligned_yaw();
    
    if (!yaw_aligned) {
        // Check yaw alignment prerequisites
        bool mag_healthy = compass.healthy();
        bool gps_course_valid = gps.status() >= AP_GPS::GPS_OK_FIX_3D && 
                               gps.ground_speed() > 2.0f;
        
        if (!mag_healthy && !gps_course_valid) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "No yaw reference: compass unhealthy, GPS speed low");
        } else if (!mag_healthy) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                            "Yaw alignment using GPS course only");
        } else if (!gps_course_valid) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                            "Yaw alignment using compass only");
        }
        
        // Check for magnetic interference
        Vector3f mag_field = compass.get_field();
        float mag_strength = mag_field.length();
        float expected_strength = compass.get_expected_mag_field_strength();
        
        if (fabsf(mag_strength - expected_strength) > expected_strength * 0.3f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                            "Magnetic interference may delay yaw alignment");
        }
        
    } else {
        // Yaw alignment complete - enable full navigation
        if (!navigation.is_enabled()) {
            navigation.enable();
            gcs().send_text(MAV_SEVERITY_INFO, "Navigation enabled - yaw aligned");
        }
    }
    
    // Log yaw alignment status and health
    Log_Write_YAW_ALIGNMENT(yaw_aligned, mag_healthy, gps_course_valid);
}
```

**Note**: Yaw alignment is required for absolute position navigation and heading control
**Warning**: Poor yaw alignment can cause navigation errors and course deviations

---

## Common Usage Patterns

### Basic Navigation Setup

```cpp
// Initialize and configure EKF2 system
void setup_navigation_system() {
    // Initialize the filter
    if (!ekf2.InitialiseFilter()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF2 initialization failed");
        return;
    }
    
    // Set origin if not automatically set
    Location origin = get_home_location();
    if (!ekf2.setOriginLLH(origin)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Failed to set EKF2 origin");
    }
    
    // Enable monitoring
    navigation_monitoring_enabled = true;
}

// Main navigation update loop
void update_navigation() {
    // Update filter with latest sensor data
    ekf2.UpdateFilter();
    
    // Check overall health
    if (!ekf2.healthy()) {
        handle_navigation_failure();
        return;
    }
    
    // Get navigation estimates
    Vector2p pos_ne;
    postype_t pos_d;
    Vector3f vel_ned;
    Vector3f attitude;
    
    bool pos_valid = ekf2.getPosNE(pos_ne) && ekf2.getPosD(pos_d);
    ekf2.getVelNED(vel_ned);
    ekf2.getEulerAngles(attitude);
    
    // Use estimates for control
    if (pos_valid) {
        position_control.set_position_estimate(pos_ne.x, pos_ne.y, -pos_d);
    }
    velocity_control.set_velocity_estimate(vel_ned);
    attitude_control.set_attitude_estimate(attitude);
}
```

### Advanced Diagnostic Monitoring

```cpp
void comprehensive_ekf_monitoring() {
    // Monitor innovations and test ratios
    Vector3f vel_innov, pos_innov, mag_innov;
    float tas_innov, yaw_innov;
    
    if (ekf2.getInnovations(vel_innov, pos_innov, mag_innov, tas_innov, yaw_innov)) {
        monitor_innovation_health(vel_innov, pos_innov, mag_innov, tas_innov, yaw_innov);
    }
    
    // Check variance ratios
    float vel_var, pos_var, hgt_var, tas_var;
    Vector3f mag_var;
    Vector2f pos_offset;
    
    if (ekf2.getVariances(vel_var, pos_var, hgt_var, mag_var, tas_var, pos_offset)) {
        monitor_variance_health(vel_var, pos_var, hgt_var, mag_var, tas_var);
    }
    
    // Monitor filter status
    nav_filter_status status;
    ekf2.getFilterStatus(status);
    validate_navigation_readiness(status);
    
    // Check for faults
    uint16_t faults;
    ekf2.getFilterFaults(faults);
    if (faults != 0) {
        handle_filter_faults(faults);
    }
}
```

---

## Parameter Configuration

The NavEKF2 system provides extensive configuration through parameters. Key parameters for API users:

### Core Configuration
- **EK2_ENABLE**: Enable/disable EKF2 (0=disabled, 1=enabled)
- **EK2_IMU_MASK**: Bitmask of IMUs to use for EKF cores
- **EK2_GPS_TYPE**: GPS fusion mode (0=3D velocity, 1=2D velocity, 2=no velocity, 3=no GPS)

### Sensor Noise Parameters
- **EK2_GPS_DELAY**: GPS measurement delay (ms)
- **EK2_POSNE_M_NSE**: GPS horizontal position noise (m)
- **EK2_VELD_M_NSE**: GPS vertical velocity noise (m/s)
- **EK2_MAGVAR**: Magnetometer noise (gauss)
- **EK2_WIND_P_NSE**: Wind process noise (m/s²)

### Innovation Gates
- **EK2_VEL_I_GATE**: GPS velocity innovation gate (%)
- **EK2_POS_I_GATE**: GPS position innovation gate (%)
- **EK2_MAG_I_GATE**: Magnetometer innovation gate (%)
- **EK2_TAS_I_GATE**: Airspeed innovation gate (%)

---

## Error Codes and Troubleshooting

### Common Error Conditions

| Error Code | Description | Typical Causes | Recommended Actions |
|------------|-------------|----------------|-------------------|
| **Quaternion NaN** | Attitude estimation failed | Sensor failure, extreme motion | Check IMU health, reduce vibration |
| **Velocity NaN** | Velocity estimation failed | GPS loss, sensor inconsistency | Verify GPS and IMU operation |
| **High Innovation** | Measurement inconsistency | Sensor drift, interference | Calibrate sensors, check mounting |
| **Poor GPS Quality** | GPS signal degraded | Signal blockage, multipath | Change location, check antenna |
| **Magnetometer Fault** | Compass measurement problem | Magnetic interference | Compass calibration, check environment |

### Performance Optimization

- **Update Rate**: Call `UpdateFilter()` at consistent 400Hz intervals
- **Load Balancing**: Monitor multiple cores with `getFramesSincePredict()`
- **Memory Usage**: Limit number of active cores based on available RAM
- **Innovation Monitoring**: Use innovation data for predictive maintenance

---

## References

### Source Code Files
- `libraries/AP_NavEKF2/AP_NavEKF2.h` - Frontend class definition and interface documentation
- `libraries/AP_NavEKF2/AP_NavEKF2_core.h` - Backend class definition and algorithm interfaces  
- `libraries/AP_NavEKF2/AP_NavEKF2_Outputs.cpp` - Output method implementations and health monitoring

### Related Documentation
- [NavEKF2 Integration Guide](integration_guide.md) - System integration procedures
- [Sensor Fusion Guide](sensor_fusion_guide.md) - Sensor configuration and fusion details
- [NavEKF2 Overview](README.md) - System architecture and operational concepts

### External References
- **EKF Derivation**: [GitHub - InertialNav](https://github.com/priseborough/InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/GenerateNavFilterEquations.m)
- **ArduPilot Documentation**: [ardupilot.org](https://ardupilot.org/)
- **MAVLink Protocol**: [mavlink.io](https://mavlink.io/)

---

*This API reference provides comprehensive documentation for the ArduPilot NavEKF2 navigation system. For additional support, consult the ArduPilot community forums and development documentation.*