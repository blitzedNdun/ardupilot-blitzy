# AP_AHRS API Reference Documentation

## Overview

The AP_AHRS (Attitude and Heading Reference System) library provides comprehensive attitude estimation, navigation state management, and sensor fusion capabilities for autonomous vehicles. This document serves as the complete API reference for all public interfaces, classes, and methods within the AHRS subsystem.

**Key Features:**
- Multi-backend architecture supporting DCM, EKF2, EKF3, External, and Simulation systems
- Real-time sensor fusion combining IMU, GPS, compass, barometer, and auxiliary sensors
- Thread-safe access patterns with semaphore-based protection
- Multiple coordinate frame transformations and attitude representations
- Safety-critical error handling and failover mechanisms
- Performance-optimized algorithms supporting control rates up to 8kHz

**Design Philosophy:**
The AP_AHRS system follows a modular backend architecture where the main `AP_AHRS` class provides a unified interface while delegating actual estimation to specialized backend implementations. This design enables seamless switching between different estimation algorithms while maintaining consistent API behavior.

---

## Table of Contents

1. [Core Classes](#core-classes)
2. [Main AP_AHRS Class](#main-ap_ahrs-class)
3. [Backend Architecture](#backend-architecture)
4. [Attitude Estimation Backends](#attitude-estimation-backends)
5. [AHRS View System](#ahrs-view-system)
6. [Thread Safety and Concurrency](#thread-safety-and-concurrency)
7. [Mathematical Foundations](#mathematical-foundations)
8. [Performance Characteristics](#performance-characteristics)
9. [Safety-Critical Guidelines](#safety-critical-guidelines)
10. [Usage Examples](#usage-examples)

---

## Core Classes

The AP_AHRS system consists of six primary classes that work together to provide comprehensive attitude and navigation capabilities:

| Class | Purpose | Thread Safety | Performance Impact |
|-------|---------|---------------|-------------------|
| `AP_AHRS` | Main interface and backend coordinator | Full (semaphore-protected) | Low overhead |
| `AP_AHRS_Backend` | Abstract backend interface | Implementation-dependent | N/A (abstract) |
| `AP_AHRS_DCM` | Direction Cosine Matrix implementation | Thread-safe | Medium CPU usage |
| `AP_AHRS_External` | Third-party system integration | Thread-safe | Low CPU usage |
| `AP_AHRS_SIM` | SITL simulation backend | Thread-safe | Variable |
| `AP_AHRS_View` | Alternative attitude representation | Thread-safe via parent | Minimal overhead |

---

## Main AP_AHRS Class

### Class Declaration

```cpp
class AP_AHRS : public AP_AHRS_DCM
```

The `AP_AHRS` class serves as the primary interface for all attitude and heading reference operations. It implements a singleton pattern and coordinates multiple backend implementations to provide robust, accurate attitude estimation.

**Inheritance Hierarchy:**
- Inherits from `AP_AHRS_DCM` for fallback DCM capability
- Manages multiple backend instances (EKF2, EKF3, External, Simulation)
- Provides unified API regardless of active backend

### Constructor and Initialization

#### AP_AHRS()

```cpp
AP_AHRS()
```

**Description:**
Constructs the main AHRS instance with default parameters and initializes all supported backends. This constructor sets up the backend array, parameter tables, and initial state variables.

**Initialization Sequence:**
1. Initialize parameter table with default values
2. Set up backend array with compile-time feature flags
3. Initialize state estimation structures
4. Configure default vehicle class as UNKNOWN
5. Set initial attitude estimates to level flight

**Thread Safety:** Constructor is not thread-safe and must be called during single-threaded initialization phase.

**Performance:** Minimal impact - primarily structure initialization.

**Safety Considerations:**
- Must be called before any other AHRS operations
- Failure to initialize properly may result in undefined behavior
- Backend availability depends on compile-time feature flags

### Core State Management

#### update()

```cpp
void update()
```

**Description:**
Primary update method that must be called regularly to maintain current attitude and navigation estimates. This method coordinates all active backends, selects the best estimate, and updates the unified state.

**Update Process:**
1. **Backend Updates**: Calls update() on all active backends
2. **Quality Assessment**: Evaluates each backend's health and accuracy
3. **Primary Selection**: Chooses best backend based on quality metrics
4. **State Copy**: Copies selected backend's estimates to unified state
5. **Derived Calculations**: Updates trigonometric values and sensor outputs
6. **Logging**: Records attitude and navigation data for analysis

**Performance Requirements:**
- **Execution Frequency**: 50-400Hz typical, configurable based on vehicle needs
- **Maximum Latency**: <2.5ms from sensor update to attitude availability
- **CPU Usage**: 5-15% on typical flight controller hardware
- **Memory Access**: ~500 bytes of shared state per update

**Thread Safety:**
Protected by internal semaphore (`_rsem`). Multiple threads may call update() simultaneously, but only one will execute at a time. Other threads will block until the update completes.

**Critical Timing:**
```cpp
// Typical update timing requirements:
// - IMU update rate: 1-8kHz
// - AHRS update rate: 50-400Hz  
// - Maximum acceptable jitter: 100µs
// - Sensor fusion delay budget: <10ms
```

**Error Conditions:**
- If no backends are healthy, falls back to DCM if available
- Logs error messages and sets appropriate status flags
- Maintains last-known-good attitude estimates during failures

**Usage Example:**
```cpp
void main_control_loop() {
    // Update AHRS at 400Hz
    ahrs.update();
    
    // Access updated attitude
    float roll = ahrs.roll;
    float pitch = ahrs.pitch;
    float yaw = ahrs.yaw;
    
    // Use in control calculations...
}
```

#### initialised()

```cpp
bool initialised() const
```

**Description:**
Returns whether the AHRS system has completed initialization and is ready for attitude estimation. This includes backend initialization, sensor calibration completion, and initial attitude convergence.

**Initialization Criteria:**
- At least one backend reports as initialized
- Primary sensors (IMU, compass) are calibrated and healthy
- Initial attitude estimate has converged (typically within 10° of true attitude)
- Home position has been established (if GPS-dependent backend is primary)

**Return Value:**
- `true`: System is initialized and providing reliable attitude estimates
- `false`: System is still initializing or has failed initialization

**Performance:** O(1) operation, <1µs execution time.

**Thread Safety:** Read-only operation, safe for concurrent access.

**Usage Guidelines:**
- Check before using attitude estimates in safety-critical applications
- Re-check after backend failures or sensor recalibration
- Use in pre-arm checks to ensure system readiness

#### set_home()

```cpp
bool set_home(const Location &loc) WARN_IF_UNUSED
```

**Description:**
Establishes the home position for navigation reference. This location serves as the origin for relative position calculations and return-to-launch operations.

**Parameters:**
- `loc`: Location structure containing latitude, longitude, altitude, and optional flags

**Location Structure Requirements:**
```cpp
struct Location {
    int32_t lat;        // Latitude in 1e-7 degrees
    int32_t lng;        // Longitude in 1e-7 degrees  
    int32_t alt;        // Altitude in centimeters
    uint16_t flags;     // Altitude reference flags
};
```

**Setting Process:**
1. **Validation**: Verifies location is within valid Earth coordinates
2. **Backend Notification**: Informs all backends of new home position
3. **Origin Update**: Updates navigation filter origins if supported
4. **Relative Reset**: Resets relative position calculations
5. **Storage**: Optionally saves home position to persistent storage

**Return Value:**
- `true`: Home position set successfully
- `false`: Invalid location, backend failure, or system not ready

**Thread Safety:** Protected by internal semaphore during position updates.

**Performance Impact:** 10-50µs depending on active backends and storage operations.

**Coordinate System:**
- **Latitude/Longitude**: WGS84 datum, 1e-7 degree resolution
- **Altitude Reference**: Configurable (MSL, AGL, terrain-relative)
- **Precision**: Typically ±1 meter horizontal, ±1 meter vertical

**Safety Considerations:**
- Home position affects numerous safety features (RTL, geofencing)
- Invalid home position may compromise emergency procedures
- Should be set during pre-flight checks when GPS accuracy is optimal

**Usage Example:**
```cpp
// Set home during pre-flight initialization
Location home_pos;
if (gps.location_is_good()) {
    home_pos = gps.location();
    if (!ahrs.set_home(home_pos)) {
        // Handle home setting failure
        gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set home position");
    }
}
```

#### get_home()

```cpp
bool get_home(Location &loc) const WARN_IF_UNUSED
```

**Description:**
Retrieves the currently configured home position. This location represents the navigation origin and is used for relative position calculations throughout the system.

**Parameters:**
- `loc`: [out] Location structure to receive home position data

**Return Value:**
- `true`: Home position is set and valid, `loc` contains home coordinates
- `false`: Home position not set or invalid, `loc` contents undefined

**Data Validity:**
The returned home position is valid only when:
- `set_home()` has been called successfully
- Home position has not been invalidated by system reset
- Location coordinates are within valid Earth bounds

**Thread Safety:** Read-only operation, safe for concurrent access.

**Performance:** O(1) memory copy operation, <1µs execution time.

**Usage Examples:**
```cpp
// Get home for RTL calculation
Location home;
if (ahrs.get_home(home)) {
    float distance_to_home = current_loc.get_distance(home);
    float bearing_to_home = current_loc.get_bearing_to(home);
}

// Validate home before flight
Location stored_home;
if (!ahrs.get_home(stored_home)) {
    // Home not set - prevent arming
    pre_arm_failure("Home position not set");
}
```

### Attitude Estimation Interface

#### get_rotation_body_to_ned()

```cpp
const Matrix3f &get_rotation_body_to_ned() const
```

**Description:**
Returns the Direction Cosine Matrix (DCM) representing the rotation from body frame to North-East-Down (NED) frame. This matrix provides the complete 3D orientation of the vehicle.

**Mathematical Definition:**
The DCM transforms vectors from vehicle body coordinates to Earth-fixed NED coordinates:

```
[north]   [R11 R12 R13] [x_body]
[east ] = [R21 R22 R23] [y_body]
[down ]   [R31 R32 R33] [z_body]
```

**Matrix Properties:**
- **Orthogonal**: R^T × R = I (transpose equals inverse)
- **Determinant**: det(R) = +1 (proper rotation, no reflection)
- **Columns**: [north_vector, east_vector, down_vector] in body frame
- **Rows**: [x_axis, y_axis, z_axis] directions in NED frame

**Frame Definitions:**
- **Body Frame**: X-forward, Y-right, Z-down (vehicle axes)
- **NED Frame**: X-north, Y-east, Z-down (Earth-fixed)

**Return Value:**
Reference to 3x3 rotation matrix with the following structure:
```cpp
Matrix3f dcm = ahrs.get_rotation_body_to_ned();
// dcm.a.x = North component of X-body axis
// dcm.a.y = East component of X-body axis  
// dcm.a.z = Down component of X-body axis
// dcm.b.x = North component of Y-body axis
// dcm.b.y = East component of Y-body axis
// dcm.b.z = Down component of Y-body axis
// dcm.c.x = North component of Z-body axis
// dcm.c.y = East component of Z-body axis
// dcm.c.z = Down component of Z-body axis
```

**Thread Safety:** Read-only access to pre-computed matrix, safe for concurrent use.

**Performance:** O(1) reference return, <1µs access time.

**Accuracy Specifications:**
- **Angular Resolution**: Typically 0.1° (1.7 mrad) or better
- **Update Rate**: Matches AHRS update frequency (50-400Hz)
- **Latency**: <2.5ms from IMU measurement to matrix availability
- **Stability**: <1° drift per hour under normal conditions

**Usage Examples:**
```cpp
// Transform body-frame acceleration to NED
Vector3f body_accel = imu.get_accel();
Vector3f ned_accel = ahrs.get_rotation_body_to_ned() * body_accel;

// Extract individual orientation vectors
Matrix3f dcm = ahrs.get_rotation_body_to_ned();
Vector3f north_in_body = dcm.a;    // Which way is north in body frame
Vector3f east_in_body = dcm.b;     // Which way is east in body frame
Vector3f down_in_body = dcm.c;     // Which way is down in body frame
```

**Error Handling:**
The matrix is always valid but accuracy depends on:
- Sensor health and calibration quality
- Magnetic interference and GPS availability
- Vehicle motion and observability conditions

**See Also:** `get_quaternion()`, `get_euler_angles()`

#### get_quaternion()

```cpp
bool get_quaternion(Quaternion &quat) const WARN_IF_UNUSED
```

**Description:**
Retrieves the vehicle's attitude as a unit quaternion representing the rotation from body frame to NED frame. Quaternions provide a singularity-free attitude representation ideal for 3D rotations and mathematical operations.

**Quaternion Definition:**
A unit quaternion q = [w, x, y, z] where:
- **w**: Scalar component (cos(θ/2) for rotation angle θ)
- **x, y, z**: Vector components representing rotation axis scaled by sin(θ/2)
- **Constraint**: |q| = w² + x² + y² + z² = 1 (unit magnitude)

**Mathematical Properties:**
- **Singularity-Free**: No gimbal lock issues unlike Euler angles
- **Compact**: 4 parameters vs 9 for rotation matrices
- **Efficient**: Fast composition and interpolation operations
- **Precise**: Minimal numerical drift when properly normalized

**Parameters:**
- `quat`: [out] Quaternion object to receive attitude data

**Return Value:**
- `true`: Valid quaternion retrieved, represents current vehicle attitude
- `false`: Quaternion unavailable due to backend failure or initialization

**Coordinate Frame Convention:**
The quaternion represents rotation from vehicle body frame to NED Earth frame:
```cpp
Vector3f ned_vector = quat.earth_to_body(body_vector);  // Body to NED
Vector3f body_vector = quat.body_to_earth(ned_vector);  // NED to body
```

**Thread Safety:** Read operation with internal state copy, safe for concurrent access.

**Performance:** 
- **Execution Time**: <5µs including validation
- **Memory**: 16 bytes (4 float values)
- **Computational Cost**: Minimal - direct state copy

**Accuracy Characteristics:**
- **Angular Precision**: Limited by underlying attitude estimator (~0.1°)
- **Normalization**: Automatically maintained as unit quaternion
- **Update Frequency**: Matches AHRS update rate (50-400Hz)
- **Numerical Stability**: IEEE 754 single precision (23-bit mantissa)

**Usage Examples:**
```cpp
// Basic quaternion retrieval
Quaternion attitude_quat;
if (ahrs.get_quaternion(attitude_quat)) {
    // Use quaternion for attitude control
    Vector3f error_quat = target_quat.inverse() * attitude_quat;
    Vector3f angular_error = error_quat.to_axis_angle();
}

// Convert to other representations
Quaternion quat;
if (ahrs.get_quaternion(quat)) {
    // Convert to Euler angles
    float roll, pitch, yaw;
    quat.to_euler(roll, pitch, yaw);
    
    // Convert to rotation matrix
    Matrix3f dcm;
    quat.rotation_matrix(dcm);
}

// Quaternion interpolation for smooth transitions
Quaternion current_quat, target_quat;
if (ahrs.get_quaternion(current_quat)) {
    Quaternion interpolated = current_quat.slerp(target_quat, alpha);
}
```

**Error Conditions:**
- Returns `false` if primary backend is unhealthy
- Returns `false` during system initialization
- Quaternion may be identity [1,0,0,0] during failures

**Validation Guidelines:**
```cpp
Quaternion quat;
if (ahrs.get_quaternion(quat)) {
    // Verify quaternion is normalized
    float magnitude = quat.length();
    if (fabsf(magnitude - 1.0f) > 0.001f) {
        // Handle normalization error
        quat.normalize();
    }
}
```

**Mathematical Operations:**
```cpp
// Quaternion composition (order matters!)
Quaternion total_rotation = q1 * q2;  // First q1, then q2

// Quaternion conjugate (inverse rotation)
Quaternion inverse_attitude = attitude_quat.inverse();

// Vector rotation
Vector3f rotated_vector = quat.earth_to_body(original_vector);
```

**See Also:** `get_rotation_body_to_ned()`, `roll`, `pitch`, `yaw`

#### roll, pitch, yaw

```cpp
float roll;      // Roll angle in radians
float pitch;     // Pitch angle in radians  
float yaw;       // Yaw angle in radians
```

**Description:**
Public member variables providing direct access to vehicle Euler angles in radians. These represent the vehicle's orientation in the standard aerospace sequence: roll (bank), pitch (elevation), and yaw (heading).

**Euler Angle Definitions:**
- **Roll (φ)**: Rotation about vehicle X-axis (longitudinal)
  - Positive: Right wing down
  - Range: [-π, +π] radians (-180° to +180°)
  - Zero: Wings level

- **Pitch (θ)**: Rotation about vehicle Y-axis (lateral)  
  - Positive: Nose up
  - Range: [-π/2, +π/2] radians (-90° to +90°)
  - Zero: Level flight attitude

- **Yaw (ψ)**: Rotation about vehicle Z-axis (vertical)
  - Positive: Nose right (clockwise from above)
  - Range: [-π, +π] radians (-180° to +180°)
  - Zero: Aligned with magnetic or GPS north

**Mathematical Relationship:**
These angles follow the aerospace Z-Y-X rotation sequence:
```
R_total = R_z(yaw) × R_y(pitch) × R_x(roll)
```

**Update Frequency:** 
Updated every `update()` call at the configured AHRS rate (typically 50-400Hz).

**Thread Safety:** 
Read-only access is safe. Values are atomically updated by the main update thread.

**Precision and Accuracy:**
- **Resolution**: Single precision float (~7 decimal digits)
- **Typical Accuracy**: 0.1-1.0° depending on sensor quality and conditions
- **Angular Rate Limit**: Slew rate limited based on gyroscope capabilities
- **Singularity Handling**: Pitch angles near ±90° may show numerical instability

**Coordinate Frame Reference:**
All angles measured in vehicle body frame relative to NED Earth frame:
- **North**: 0° yaw reference (magnetic or true north)
- **East**: +90° yaw direction
- **Down**: Positive pitch reference (gravity vector)

**Usage Examples:**
```cpp
// Direct angle access
float current_roll = ahrs.roll;
float current_pitch = ahrs.pitch;
float current_yaw = ahrs.yaw;

// Convert to degrees for display
float roll_deg = degrees(ahrs.roll);
float pitch_deg = degrees(ahrs.pitch);
float yaw_deg = degrees(ahrs.yaw);

// Use in control calculations
float roll_error = target_roll - ahrs.roll;
float pitch_error = target_pitch - ahrs.pitch;

// Check attitude limits
if (fabsf(ahrs.roll) > radians(45)) {
    // Roll angle exceeds 45 degrees
    trigger_attitude_alarm();
}
```

**Gimbal Lock Considerations:**
Euler angles suffer from gimbal lock when pitch approaches ±90°:
```cpp
// Check for gimbal lock conditions
if (fabsf(ahrs.pitch) > radians(85)) {
    // Near gimbal lock - consider using quaternions
    Quaternion quat;
    if (ahrs.get_quaternion(quat)) {
        // Use quaternion-based attitude control
    }
}
```

**Performance Characteristics:**
- **Access Time**: <1µs (direct memory access)
- **Memory Footprint**: 12 bytes (3 × 4-byte floats)
- **Computational Cost**: Zero (pre-calculated values)

**Error Handling:**
- Values remain at last-known-good estimates during sensor failures
- May show drift or bias during GPS/compass outages
- Pitch may be unreliable during high-g maneuvers

**Safety Considerations:**
- Always validate angles are within expected operational ranges
- Monitor for sudden attitude changes that may indicate sensor failures
- Use redundant attitude sources for safety-critical applications

**See Also:** `roll_sensor`, `pitch_sensor`, `yaw_sensor` (centidegree versions)

#### sin_roll(), cos_roll(), sin_pitch(), cos_pitch(), sin_yaw(), cos_yaw()

```cpp
float sin_roll() const;    // Sine of roll angle
float cos_roll() const;    // Cosine of roll angle
float sin_pitch() const;   // Sine of pitch angle
float cos_pitch() const;   // Cosine of pitch angle
float sin_yaw() const;     // Sine of yaw angle
float cos_yaw() const;     // Cosine of yaw angle
```

**Description:**
Pre-computed trigonometric functions of the vehicle's Euler angles. These values are calculated once per AHRS update and cached for efficient access, avoiding repeated trigonometric calculations in performance-critical control loops.

**Mathematical Definitions:**
- **sin_roll()**: sin(φ) where φ is the roll angle in radians
- **cos_roll()**: cos(φ) where φ is the roll angle in radians
- **sin_pitch()**: sin(θ) where θ is the pitch angle in radians
- **cos_pitch()**: cos(θ) where θ is the pitch angle in radians
- **sin_yaw()**: sin(ψ) where ψ is the yaw angle in radians
- **cos_yaw()**: cos(ψ) where ψ is the yaw angle in radians

**Performance Benefits:**
- **Computational Efficiency**: Avoids repeated sin/cos calculations (50-100 CPU cycles each)
- **Consistent Values**: All calculations in a control cycle use identical trig values
- **Memory Locality**: Values stored together for efficient cache usage
- **Precision**: Single computation reduces floating-point accumulation errors

**Update Synchronization:**
All trigonometric values are updated atomically during each `update()` call, ensuring mathematical consistency between sine and cosine pairs:
```cpp
// Guaranteed to satisfy: sin²(θ) + cos²(θ) = 1.0 ± floating point epsilon
float identity_check = sin_pitch() * sin_pitch() + cos_pitch() * cos_pitch();
```

**Thread Safety:** Read-only access, safe for concurrent use after AHRS update.

**Numerical Precision:**
- **Accuracy**: Limited by input angle precision and IEEE 754 single precision
- **Range**: All values in [-1.0, +1.0] as expected for trigonometric functions
- **Special Cases**: cos(±90°) ≈ 0, sin(0°) = 0, cos(0°) = 1

**Common Usage Patterns:**
```cpp
// Coordinate frame transformations
Vector3f body_to_ned_transform(const Vector3f &body_vec) {
    float sr = ahrs.sin_roll();
    float cr = ahrs.cos_roll();
    float sp = ahrs.sin_pitch();
    float cp = ahrs.cos_pitch();
    float sy = ahrs.sin_yaw();
    float cy = ahrs.cos_yaw();
    
    // Full 3D rotation from body to NED
    Vector3f ned_vec;
    ned_vec.x = cp*cy*body_vec.x + (sr*sp*cy - cr*sy)*body_vec.y + (cr*sp*cy + sr*sy)*body_vec.z;
    ned_vec.y = cp*sy*body_vec.x + (sr*sp*sy + cr*cy)*body_vec.y + (cr*sp*sy - sr*cy)*body_vec.z;
    ned_vec.z = -sp*body_vec.x + sr*cp*body_vec.y + cr*cp*body_vec.z;
    return ned_vec;
}

// Control system applications
void attitude_controller() {
    // Roll stabilization
    float roll_rate_target = k_p_roll * (target_roll - ahrs.roll);
    float roll_torque = roll_rate_target * ahrs.cos_pitch();  // Pitch compensation
    
    // Gravity compensation
    float pitch_accel_compensation = 9.81f * ahrs.sin_pitch();
    
    // Heading hold with bank angle compensation
    float yaw_rate_limit = max_yaw_rate * ahrs.cos_roll();  // Reduce yaw authority when banked
}

// Navigation calculations
void wind_estimation() {
    float ground_speed_north = total_ground_speed * ahrs.cos_yaw();
    float ground_speed_east = total_ground_speed * ahrs.sin_yaw();
    
    float airspeed_north = airspeed * ahrs.cos_pitch() * ahrs.cos_yaw();
    float airspeed_east = airspeed * ahrs.cos_pitch() * ahrs.sin_yaw();
    
    // Wind = Ground Speed - Air Speed
    wind_north = ground_speed_north - airspeed_north;
    wind_east = ground_speed_east - airspeed_east;
}
```

**Performance Measurements:**
- **Access Time**: <1µs per function (direct memory read)
- **Update Cost**: ~10µs for all six values (single sin/cos calculation each)
- **Memory Usage**: 24 bytes total (6 × 4-byte floats)
- **Cache Efficiency**: High locality when accessing multiple values

**Validation and Error Checking:**
```cpp
// Verify trigonometric identity (debugging/validation)
void validate_trig_consistency() {
    float roll_identity = ahrs.sin_roll()*ahrs.sin_roll() + ahrs.cos_roll()*ahrs.cos_roll();
    float pitch_identity = ahrs.sin_pitch()*ahrs.sin_pitch() + ahrs.cos_pitch()*ahrs.cos_pitch();
    float yaw_identity = ahrs.sin_yaw()*ahrs.sin_yaw() + ahrs.cos_yaw()*ahrs.cos_yaw();
    
    const float epsilon = 1e-6f;
    assert(fabsf(roll_identity - 1.0f) < epsilon);
    assert(fabsf(pitch_identity - 1.0f) < epsilon);
    assert(fabsf(yaw_identity - 1.0f) < epsilon);
}

// Check for NaN or infinite values
bool trig_values_valid() {
    return isfinite(ahrs.sin_roll()) && isfinite(ahrs.cos_roll()) &&
           isfinite(ahrs.sin_pitch()) && isfinite(ahrs.cos_pitch()) &&
           isfinite(ahrs.sin_yaw()) && isfinite(ahrs.cos_yaw());
}
```

**Optimization Guidelines:**
- Cache multiple trig values when used together to improve performance
- Prefer these pre-computed values over calling sin()/cos() on angles directly
- Use in matrix operations where possible to maximize computational efficiency

**See Also:** `roll`, `pitch`, `yaw`, `get_rotation_body_to_ned()`

### Navigation and Position Interface

#### get_location()

```cpp
bool get_location(Location &loc) const WARN_IF_UNUSED
```

**Description:**
Retrieves the vehicle's current estimated position as a geographic location. This represents the best available position estimate from GPS, dead reckoning, or other navigation sources integrated through the active backend.

**Parameters:**
- `loc`: [out] Location structure to receive current position data

**Location Structure:**
```cpp
struct Location {
    int32_t lat;        // Latitude in degrees × 1e7 (WGS84)
    int32_t lng;        // Longitude in degrees × 1e7 (WGS84)
    int32_t alt;        // Altitude in centimeters (reference frame dependent)
    uint16_t flags;     // Altitude reference and option flags
};
```

**Return Value:**
- `true`: Valid position estimate available, `loc` contains current position
- `false`: Position unavailable due to GPS loss, backend failure, or initialization

**Position Sources:**
The returned location may be derived from:
- **GPS/GNSS**: Primary source for absolute positioning (typical accuracy: 1-5m)
- **Visual Odometry**: Camera-based positioning (accuracy varies with conditions)
- **Dead Reckoning**: IMU-based position estimation (accuracy degrades over time)
- **External Navigation**: Third-party positioning systems
- **Sensor Fusion**: Combination of multiple sources via Extended Kalman Filter

**Coordinate System:**
- **Datum**: WGS84 (World Geodetic System 1984)
- **Latitude**: Positive north, negative south (-90° to +90°)
- **Longitude**: Positive east, negative west (-180° to +180°)
- **Altitude**: MSL (Mean Sea Level), AGL (Above Ground Level), or relative to origin

**Thread Safety:** Read operation with internal state copy, safe for concurrent access.

**Performance Characteristics:**
- **Execution Time**: <10µs including validation
- **Update Rate**: Matches AHRS update frequency (50-400Hz)
- **Memory**: 14 bytes (Location structure size)
- **Computational Cost**: Direct state copy from active backend

**Accuracy Specifications:**
- **GPS Mode**: 1-5m CEP (Circular Error Probable) under good conditions
- **RTK Mode**: 0.01-0.1m CEP with base station corrections
- **Dead Reckoning**: Accuracy degrades at ~1-5% of distance traveled
- **Altitude**: 1-10m accuracy depending on barometer calibration and GPS quality

**Usage Examples:**
```cpp
// Basic position retrieval
Location current_pos;
if (ahrs.get_location(current_pos)) {
    // Use position for navigation
    float lat_deg = current_pos.lat * 1e-7f;
    float lng_deg = current_pos.lng * 1e-7f;
    float alt_m = current_pos.alt * 0.01f;
}

// Distance and bearing calculations
Location current_pos, target_pos;
if (ahrs.get_location(current_pos)) {
    float distance_m = current_pos.get_distance(target_pos);
    float bearing_deg = current_pos.get_bearing_to(target_pos);
    
    // Navigate toward target
    if (distance_m > 1.0f) {  // Within 1m tolerance
        navigate_to_bearing(bearing_deg);
    }
}

// Position validation
Location pos;
if (ahrs.get_location(pos)) {
    // Check if position is reasonable
    if (pos.lat == 0 && pos.lng == 0) {
        // Invalid position (0,0) - likely GPS failure
        handle_position_failure();
    }
    
    // Validate altitude is reasonable
    if (pos.alt < -1000 || pos.alt > 5000000) {  // -10m to 50km
        // Altitude out of reasonable range
        handle_altitude_error();
    }
}
```

**Error Conditions:**
- **GPS Loss**: Returns `false` when GPS signal is lost and no alternative source available
- **Backend Failure**: Returns `false` if primary navigation backend fails
- **Initialization**: Returns `false` during system startup before first position fix
- **Invalid Data**: May return `false` if position estimate fails sanity checks

**Position Quality Assessment:**
```cpp
Location pos;
if (ahrs.get_location(pos)) {
    // Check GPS status for quality assessment
    uint8_t gps_sats = gps.num_sats();
    float hdop = gps.get_hdop();
    
    if (gps_sats >= 6 && hdop < 2.0f) {
        // Good GPS fix - position is reliable
        use_position_for_navigation(pos);
    } else {
        // Poor GPS - use position with caution
        use_position_with_reduced_confidence(pos);
    }
}
```

**Altitude Reference Handling:**
```cpp
Location pos;
if (ahrs.get_location(pos)) {
    if (pos.flags & LOCATION_FLAGS_ORIGIN_ALT) {
        // Altitude relative to EKF origin
        float relative_alt_m = pos.alt * 0.01f;
    } else {
        // Absolute altitude (MSL)
        float absolute_alt_m = pos.alt * 0.01f;
    }
}
```

**Integration with Mission Planning:**
```cpp
void check_waypoint_arrival() {
    Location current_pos, waypoint;
    if (ahrs.get_location(current_pos) && get_current_waypoint(waypoint)) {
        float wp_distance = current_pos.get_distance(waypoint);
        
        if (wp_distance < waypoint_radius) {
            advance_to_next_waypoint();
        }
    }
}
```

**See Also:** `get_relative_position_NED_home()`, `get_velocity_NED()`, `get_home()`

#### get_velocity_NED()

```cpp
bool get_velocity_NED(Vector3f &vec) const WARN_IF_UNUSED
```

**Description:**
Retrieves the vehicle's current velocity vector in North-East-Down (NED) coordinates. This velocity estimate is derived from GPS Doppler measurements, accelerometer integration, or other velocity sources depending on the active backend configuration.

**Parameters:**
- `vec`: [out] Vector3f to receive velocity components in m/s
  - `vec.x`: North velocity (positive = moving north)
  - `vec.y`: East velocity (positive = moving east)  
  - `vec.z`: Down velocity (positive = descending)

**Return Value:**
- `true`: Valid velocity estimate available, `vec` contains current velocity
- `false`: Velocity unavailable due to sensor failure, backend issues, or initialization

**Velocity Sources:**
- **GPS Doppler**: Primary source for horizontal velocity (accuracy: 0.1-0.5 m/s)
- **Accelerometer Integration**: Short-term velocity estimation from IMU
- **Optical Flow**: Ground-relative velocity from camera systems
- **External Systems**: Third-party navigation providing velocity estimates
- **EKF Fusion**: Optimal combination of multiple velocity sources

**Coordinate Frame:**
- **North (X)**: Positive velocity toward magnetic or true north
- **East (Y)**: Positive velocity toward east (90° clockwise from north)
- **Down (Z)**: Positive velocity toward Earth center (descending)

**Performance Characteristics:**
- **Execution Time**: <5µs including validation
- **Update Rate**: Matches AHRS update frequency (50-400Hz)
- **Memory**: 12 bytes (Vector3f size)
- **Accuracy**: 0.1-1.0 m/s typical, depending on velocity source quality

**Thread Safety:** Read operation with internal state copy, safe for concurrent access.

**Velocity Accuracy by Source:**
| Source | Horizontal Accuracy | Vertical Accuracy | Update Rate |
|--------|-------------------|------------------|-------------|
| GPS Doppler | 0.1-0.5 m/s | 0.2-1.0 m/s | 5-20 Hz |
| IMU Integration | Degrades over time | Degrades rapidly | 100-8000 Hz |
| Optical Flow | 0.1-0.3 m/s | Not available | 10-50 Hz |
| Barometer Rate | Not available | 0.1-0.5 m/s | 25-100 Hz |

**Usage Examples:**
```cpp
// Basic velocity retrieval
Vector3f ned_velocity;
if (ahrs.get_velocity_NED(ned_velocity)) {
    float ground_speed = ned_velocity.xy().length();  // Horizontal speed
    float climb_rate = -ned_velocity.z;               // Positive up
    float track_angle = atan2f(ned_velocity.y, ned_velocity.x);  // Ground track
}

// Velocity-based control
Vector3f current_vel, target_vel;
if (ahrs.get_velocity_NED(current_vel)) {
    Vector3f vel_error = target_vel - current_vel;
    
    // Velocity controller
    Vector3f accel_target;
    accel_target.x = pid_vel_north.update(vel_error.x, dt);
    accel_target.y = pid_vel_east.update(vel_error.y, dt);
    accel_target.z = pid_vel_down.update(vel_error.z, dt);
}

// Wind estimation
Vector3f ground_vel;
Vector3f airspeed_vector = get_airspeed_3d();  // Body frame
if (ahrs.get_velocity_NED(ground_vel)) {
    // Convert airspeed to NED frame
    Vector3f airspeed_ned = ahrs.get_rotation_body_to_ned() * airspeed_vector;
    
    // Wind = Ground velocity - Air velocity
    Vector3f wind_estimate = ground_vel - airspeed_ned;
}
```

**Velocity Validation and Filtering:**
```cpp
Vector3f velocity;
if (ahrs.get_velocity_NED(velocity)) {
    // Sanity check velocity magnitudes
    float total_speed = velocity.length();
    if (total_speed > MAX_REASONABLE_SPEED) {
        // Velocity estimate may be corrupt
        handle_velocity_error();
        return;
    }
    
    // Check for sudden velocity changes (possible GPS glitch)
    static Vector3f last_velocity;
    Vector3f velocity_delta = velocity - last_velocity;
    float acceleration = velocity_delta.length() / dt;
    
    if (acceleration > MAX_REASONABLE_ACCEL) {
        // Sudden velocity change - filter or reject
        velocity = last_velocity + velocity_delta.normalized() * MAX_REASONABLE_ACCEL * dt;
    }
    
    last_velocity = velocity;
}
```

**Integration with Navigation Systems:**
```cpp
// Position prediction for control systems
Vector3f current_vel;
Location current_pos, predicted_pos;
if (ahrs.get_velocity_NED(current_vel) && ahrs.get_location(current_pos)) {
    // Predict position in 1 second
    float prediction_time = 1.0f;
    predicted_pos = current_pos;
    predicted_pos.offset(current_vel.x * prediction_time,    // North offset
                        current_vel.y * prediction_time);   // East offset
    predicted_pos.alt += current_vel.z * prediction_time * 100;  // Down (cm)
    
    // Use predicted position for path planning
    check_predicted_position_safety(predicted_pos);
}
```

**Error Handling and Fallbacks:**
```cpp
Vector3f velocity;
static Vector3f last_good_velocity;
static uint32_t last_velocity_time;

if (ahrs.get_velocity_NED(velocity)) {
    last_good_velocity = velocity;
    last_velocity_time = millis();
} else {
    // No velocity available - check how old our last estimate is
    uint32_t velocity_age = millis() - last_velocity_time;
    
    if (velocity_age < 5000) {  // Less than 5 seconds old
        // Use last known velocity with degraded confidence
        velocity = last_good_velocity;
        velocity *= 0.8f;  // Reduce confidence over time
    } else {
        // Too old - assume stationary
        velocity.zero();
    }
}
```

**Performance Optimization:**
```cpp
// Cache velocity for multiple uses in same control cycle
static Vector3f cached_velocity;
static uint32_t velocity_cache_time;

Vector3f get_cached_velocity() {
    uint32_t now = millis();
    if (now != velocity_cache_time) {
        ahrs.get_velocity_NED(cached_velocity);
        velocity_cache_time = now;
    }
    return cached_velocity;
}
```

**See Also:** `groundspeed_vector()`, `get_relative_position_NED_home()`, `wind_estimate()`

#### wind_estimate()

```cpp
bool wind_estimate(Vector3f &wind) const WARN_IF_UNUSED
```

**Description:**
Retrieves the current 3D wind estimate in North-East-Down coordinates. Wind estimation is performed by comparing GPS ground velocity with airspeed measurements, providing critical information for flight control, navigation, and mission planning.

**Parameters:**
- `wind`: [out] Vector3f to receive wind components in m/s
  - `wind.x`: North wind component (positive = wind from south, blowing north)
  - `wind.y`: East wind component (positive = wind from west, blowing east)
  - `wind.z`: Vertical wind component (positive = updraft, negative = downdraft)

**Return Value:**
- `true`: Valid wind estimate available, `wind` contains current wind vector
- `false`: Wind estimation unavailable due to insufficient data or sensor failures

**Wind Estimation Requirements:**
Wind estimation requires several conditions to be met:
- **GPS Velocity**: Accurate ground speed and track information
- **Airspeed Sensor**: Calibrated airspeed measurements (for fixed-wing)
- **Vehicle Motion**: Sufficient airspeed and maneuvering for observability
- **Sensor Health**: Both GPS and airspeed sensors must be functional

**Mathematical Foundation:**
Wind estimation uses the fundamental relationship:
```
Ground Velocity = Air Velocity + Wind Velocity
Therefore: Wind = Ground Velocity - Air Velocity
```

**Coordinate System:**
- **Meteorological Convention**: Wind direction indicates where wind is coming FROM
- **Vector Convention**: Wind vector points in direction wind is blowing TO
- **NED Frame**: Wind components in North-East-Down Earth-fixed coordinates

**Thread Safety:** Read operation with internal state copy, safe for concurrent access.

**Performance Characteristics:**
- **Execution Time**: <5µs including validation
- **Update Rate**: Typically 1-10 Hz (slower than AHRS to allow convergence)
- **Memory**: 12 bytes (Vector3f size)
- **Convergence Time**: 30-60 seconds for accurate estimate

**Wind Estimation Accuracy:**
| Condition | Horizontal Accuracy | Vertical Accuracy | Confidence |
|-----------|-------------------|------------------|------------|
| Good GPS + Airspeed | 0.5-2.0 m/s | 1-3 m/s | High |
| GPS Only (Multirotor) | 1-3 m/s | 2-5 m/s | Medium |
| Poor GPS | 2-10 m/s | Not reliable | Low |
| Hover/Low Speed | Not reliable | Not reliable | Very Low |

**Usage Examples:**
```cpp
// Basic wind retrieval and display
Vector3f wind_ned;
if (ahrs.wind_estimate(wind_ned)) {
    float wind_speed = wind_ned.xy().length();
    float wind_direction_deg = degrees(atan2f(-wind_ned.y, -wind_ned.x));  // Where FROM
    float vertical_wind = wind_ned.z;
    
    // Convert to meteorological convention (where wind is coming FROM)
    if (wind_direction_deg < 0) wind_direction_deg += 360;
    
    gcs().send_text(MAV_SEVERITY_INFO, "Wind: %.1fm/s from %.0f°", 
                   wind_speed, wind_direction_deg);
}

// Navigation compensation
Vector3f wind_estimate;
if (ahrs.wind_estimate(wind_estimate)) {
    // Compensate waypoint navigation for wind
    Vector2f wind_2d = wind_estimate.xy();
    Vector2f course_over_ground = desired_track + wind_2d;
    
    // Adjust heading to maintain ground track
    float heading_correction = atan2f(wind_2d.y, wind_2d.x);
    target_heading += heading_correction;
}

// Airspeed control with wind compensation
Vector3f wind;
if (ahrs.wind_estimate(wind)) {
    // Calculate required airspeed for desired ground speed
    Vector2f desired_ground_velocity = {target_speed, 0};  // North
    Vector2f required_air_velocity = desired_ground_velocity - wind.xy();
    
    float required_airspeed = required_air_velocity.length();
    float required_heading = atan2f(required_air_velocity.y, required_air_velocity.x);
    
    set_airspeed_target(required_airspeed);
    set_heading_target(required_heading);
}
```

**Wind Data Validation:**
```cpp
Vector3f wind;
if (ahrs.wind_estimate(wind)) {
    // Validate wind estimate is reasonable
    float wind_speed = wind.length();
    
    if (wind_speed > MAX_EXPECTED_WIND) {
        // Wind estimate may be erroneous
        gcs().send_text(MAV_SEVERITY_WARNING, "High wind estimate: %.1fm/s", wind_speed);
        
        // Use with reduced confidence or reject
        wind *= 0.5f;  // Reduce magnitude
    }
    
    // Check for rapid wind changes (possible GPS/airspeed glitch)
    static Vector3f last_wind;
    Vector3f wind_change = wind - last_wind;
    float wind_change_rate = wind_change.length() / dt;
    
    if (wind_change_rate > MAX_WIND_CHANGE_RATE) {
        // Rapid wind change - likely sensor error
        wind = last_wind;  // Use previous estimate
    }
    
    last_wind = wind;
}
```

**Advanced Wind Applications:**
```cpp
// Thermal detection and exploitation
Vector3f wind;
if (ahrs.wind_estimate(wind)) {
    float vertical_wind = wind.z;
    
    if (vertical_wind > THERMAL_THRESHOLD) {
        // Potential thermal updraft detected
        if (is_soaring_mode_available()) {
            engage_thermal_soaring();
        }
    } else if (vertical_wind < -DOWNDRAFT_THRESHOLD) {
        // Strong downdraft - may need to escape
        if (altitude_is_low()) {
            exit_soaring_mode();
        }
    }
}

// Wind-relative flight control
Vector3f wind, ground_vel;
if (ahrs.wind_estimate(wind) && ahrs.get_velocity_NED(ground_vel)) {
    // Calculate air-relative velocity
    Vector3f air_velocity = ground_vel - wind;
    float airspeed = air_velocity.length();
    
    // Use airspeed for flight envelope protection
    if (airspeed < stall_speed * 1.2f) {
        // Approaching stall in wind
        increase_throttle();
        reduce_angle_of_attack();
    }
}
```

**Integration with Mission Planning:**
```cpp
// Mission time estimation with wind
void estimate_mission_time(const Mission& mission) {
    Vector3f wind;
    float total_time = 0;
    
    if (ahrs.wind_estimate(wind)) {
        for (const auto& waypoint : mission.waypoints) {
            Vector2f leg_vector = waypoint.position - current_position;
            float leg_distance = leg_vector.length();
            
            // Calculate ground speed with wind
            Vector2f air_velocity = leg_vector.normalized() * cruise_airspeed;
            Vector2f ground_velocity = air_velocity + wind.xy();
            float ground_speed = ground_velocity.length();
            
            total_time += leg_distance / ground_speed;
        }
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Estimated mission time: %.1f min", 
                   total_time / 60.0f);
}
```

**Error Conditions and Handling:**
- **No Airspeed Sensor**: Multirotor vehicles may have limited wind estimation capability
- **Low Vehicle Speed**: Wind estimation becomes unreliable at low speeds (<3 m/s)
- **GPS Glitches**: Sudden GPS jumps can cause temporary wind estimate errors
- **Sensor Calibration**: Poor airspeed calibration directly affects wind accuracy

**See Also:** `get_velocity_NED()`, `airspeed_estimate()`, `groundspeed_vector()`

### Vehicle Motion and Control

#### set_fly_forward()

```cpp
void set_fly_forward(bool b)
```

**Description:**
Configures the AHRS system's expectation of vehicle motion patterns, specifically whether the vehicle is expected to fly primarily in its forward direction. This setting significantly influences navigation algorithms, sensor fusion weighting, and motion model assumptions across multiple subsystems.

**Parameters:**
- `b`: Boolean indicating expected flight pattern
  - `true`: Vehicle primarily flies forward (conventional flight)
  - `false`: Vehicle capable of omnidirectional motion (hover, backwards, sideways)

**Motion Model Implications:**

**When fly_forward = true**:
- Vehicle expected to move primarily in +X body axis direction
- Airspeed sensor measurements aligned with velocity vector
- GPS track should generally match vehicle heading
- Forward flight aerodynamics assumed for control responses
- Wind estimation algorithms optimized for forward motion
- Sensor fusion weighted toward forward flight characteristics

**When fly_forward = false**:
- Vehicle may hover, move sideways, or fly backwards
- No assumption about velocity direction relative to heading
- Airspeed may not indicate forward motion
- GPS track independent of vehicle heading
- Requires more complex motion models

**Vehicle-Specific Applications**:

**Fixed-Wing Aircraft**: Always true except during extreme maneuvers
- Enables simplified airspeed-to-groundspeed calculations
- Improves wind estimation accuracy
- Allows coordinated flight assumptions

**Multi-rotor (Forward Flight)**: True during waypoint navigation and high-speed flight
- Set during waypoint navigation and high-speed flight
- Enables forward flight optimization in hybrid autopilots
- Improves position hold performance in wind

**Multi-rotor (Hover/Slow)**: False during hover and precision maneuvers
- Disables forward flight assumptions
- Allows for precise multi-directional positioning
- Enables agile maneuvering capabilities

**Navigation Filter Benefits:**
- **Airspeed Integration**: Better airspeed-GPS fusion when true
- **Wind Estimation**: More accurate wind calculations in forward flight
- **Position Prediction**: Improved motion models for Kalman filtering
- **Sensor Validation**: Cross-validation of GPS and airspeed sensors

**Thread Safety:** Write operation, should be called from main thread during mode changes.

**Performance Impact:** Minimal computational overhead - primarily affects algorithm behavior.

**Setting Guidelines:**
```cpp
// Fixed-wing vehicle
void setup_plane() {
    ahrs.set_fly_forward(true);  // Always forward flight
}

// Multi-rotor vehicle mode changes
void set_flight_mode(FlightMode mode) {
    switch (mode) {
        case STABILIZE:
        case ALT_HOLD:
        case LOITER:
            ahrs.set_fly_forward(false);  // Omnidirectional capability
            break;
            
        case AUTO:
        case GUIDED:
        case RTL:
            // Check if significant forward motion expected
            if (target_speed > FORWARD_FLIGHT_THRESHOLD) {
                ahrs.set_fly_forward(true);
            } else {
                ahrs.set_fly_forward(false);
            }
            break;
    }
}

// Dynamic adjustment based on flight characteristics
void update_flight_model() {
    Vector2f ground_velocity = ahrs.groundspeed_vector();
    float ground_speed = ground_velocity.length();
    
    if (ground_speed > 5.0f) {  // 5 m/s threshold
        // Check if motion is primarily forward
        Vector3f body_velocity = ahrs.get_rotation_body_to_ned().transposed() * 
                               Vector3f(ground_velocity.x, ground_velocity.y, 0);
        
        float forward_component = body_velocity.x;
        float total_horizontal = body_velocity.xy().length();
        
        if (forward_component > 0.8f * total_horizontal) {
            ahrs.set_fly_forward(true);
        } else {
            ahrs.set_fly_forward(false);
        }
    } else {
        ahrs.set_fly_forward(false);  // Low speed - assume hover capability
    }
}
```

**Algorithm Impact Examples:**
```cpp
// Wind estimation behavior changes
void wind_estimation_with_flight_model() {
    if (ahrs.get_fly_forward()) {
        // Forward flight - use airspeed for wind calculation
        Vector3f airspeed_body = {current_airspeed, 0, 0};
        Vector3f airspeed_ned = ahrs.get_rotation_body_to_ned() * airspeed_body;
        Vector3f ground_velocity = ahrs.get_velocity_NED();
        Vector3f wind = ground_velocity - airspeed_ned;
    } else {
        // Omnidirectional flight - rely primarily on GPS for wind
        // More complex wind estimation required
    }
}

// Navigation prediction adjustments
void navigation_prediction() {
    Vector3f velocity;
    if (ahrs.get_velocity_NED(velocity)) {
        if (ahrs.get_fly_forward()) {
            // Forward flight - velocity likely to continue in current direction
            float prediction_confidence = 0.9f;
            Vector3f predicted_velocity = velocity * prediction_confidence;
        } else {
            // Omnidirectional - velocity may change rapidly
            float prediction_confidence = 0.5f;
            Vector3f predicted_velocity = velocity * prediction_confidence;
        }
    }
}
```

**EKF Integration:**
The fly_forward setting affects Extended Kalman Filter behavior:
- **Process Noise**: Different motion models have different uncertainty levels
- **Innovation Gating**: Sensor measurement validation thresholds may change
- **State Prediction**: Motion models affect how vehicle state is projected forward
- **Sensor Weighting**: GPS vs airspeed sensor fusion weights may adjust

**Safety Considerations:**
- **Incorrect Settings**: May degrade navigation accuracy, particularly for wind estimation and position prediction
- **Mode Transitions**: Ensure setting matches actual vehicle capabilities and flight characteristics
- **Sensor Dependencies**: Forward flight mode may increase reliance on airspeed sensors

**Typical Usage Patterns:**
```cpp
// Mode-based configuration
class PlaneFlightModes {
    void enter_manual_mode() { ahrs.set_fly_forward(true); }
    void enter_fbwa_mode() { ahrs.set_fly_forward(true); }
    void enter_auto_mode() { ahrs.set_fly_forward(true); }
    void enter_loiter_mode() { ahrs.set_fly_forward(false); }  // May circle
};

class CopterFlightModes {
    void enter_stabilize() { ahrs.set_fly_forward(false); }
    void enter_alt_hold() { ahrs.set_fly_forward(false); }
    void enter_loiter() { ahrs.set_fly_forward(false); }
    void enter_auto() { 
        // Depends on mission segment
        if (current_waypoint_requires_precision()) {
            ahrs.set_fly_forward(false);
        } else {
            ahrs.set_fly_forward(true);
        }
    }
};
```

**See Also:** `get_fly_forward()`, `set_vehicle_class()`, `get_velocity_NED()`

#### get_fly_forward()

```cpp
bool get_fly_forward() const
```

**Description:**
Returns whether the vehicle is currently expected to fly primarily in the forward direction, providing motion model information to other vehicle systems.

**Return Value:**
- `true`: Forward flight expected, vehicle motion primarily in +X body axis
- `false`: Omnidirectional flight capability, no primary motion direction

**Thread Safety:** Read-only operation, safe for concurrent access.

**Performance:** O(1) operation, <1µs execution time.

**Usage Applications:**
Used by navigation algorithms, wind estimation, and control systems to optimize their behavior based on expected motion patterns.

**See Also:** `set_fly_forward()`

### Vehicle Classification

#### VehicleClass Enumeration

```cpp
enum class VehicleClass : uint8_t {
    UNKNOWN,      ///< Vehicle type not yet determined
    GROUND,       ///< Land-based vehicle (rover, car)
    COPTER,       ///< Multi-rotor or helicopter
    FIXED_WING,   ///< Airplane or glider
    SUBMARINE,    ///< Underwater vehicle
};
```

**Description:**
Defines the fundamental categories of vehicles supported by the AHRS system, each with distinct motion characteristics, sensor requirements, and operational constraints.

**Vehicle Class Definitions:**

**UNKNOWN**: Default state before vehicle type is determined
- Used during system initialization
- Conservative assumptions for all algorithms
- Minimal optimization applied

**GROUND**: Land-based vehicles (rovers, cars, tracked vehicles)
- 2D motion constraint (surface-following)
- No altitude control requirements
- GPS primary navigation source
- Wheel odometry integration where available

**COPTER**: Multi-rotor and helicopter platforms
- Full 6-DOF motion capability
- Hover capability essential
- High-rate attitude control requirements
- Omnidirectional flight characteristics

**FIXED_WING**: Airplane and glider platforms
- Forward flight requirement for lift generation
- Limited maneuverability compared to rotorcraft
- Airspeed sensor integration critical
- Energy management considerations

**SUBMARINE**: Underwater vehicles
- 3D motion in fluid environment
- No GPS availability when submerged
- Pressure sensor critical for depth control
- Unique buoyancy and fluid dynamics

#### get_vehicle_class()

```cpp
VehicleClass get_vehicle_class() const
```

**Description:**
Returns the vehicle class that defines the fundamental motion characteristics and capabilities of the current platform, allowing AHRS algorithms to optimize for specific vehicle types.

**Algorithm Optimizations by Vehicle Class:**
- **Navigation Filters**: Motion models tailored to vehicle capabilities
- **Sensor Fusion**: Weighting adjustments based on vehicle requirements
- **Constraint Application**: Physical limitations specific to vehicle type
- **Performance Tuning**: Default parameters optimized for vehicle class

**Return Value:**
Current vehicle class enumeration value

**Thread Safety:** Read-only operation, safe for concurrent access.

**Performance:** O(1) operation, <1µs execution time.

**Usage Note:**
Vehicle class affects numerous AHRS behaviors and is referenced by multiple subsystems for configuration and optimization decisions.

#### set_vehicle_class()

```cpp
void set_vehicle_class(VehicleClass vclass)
```

**Description:**
Configures the AHRS system for the specified vehicle class, enabling class-specific optimizations and constraints in navigation algorithms and sensor fusion processes.

**Impact on AHRS Behavior:**

**Navigation Constraints:**
- GROUND: 2D motion, surface-following altitude
- COPTER: Full 3D omnidirectional motion
- FIXED_WING: Forward flight constraint, coordinated turns
- SUBMARINE: 3D motion, pressure-based depth control

**Sensor Prioritization:**
- Different vehicle classes rely on different sensor hierarchies
- Affects automatic sensor failover behavior
- Determines sensor fusion weightings

**Parameters:**
- `vclass`: Vehicle class enumeration value

**Thread Safety:** Write operation, should be called during initialization.

**Performance Impact:** Minimal - primarily affects algorithm configuration.

**Usage Guidelines:**
- Should be set once during vehicle initialization and not changed during normal operation
- Changing vehicle class may cause temporary navigation discontinuities as algorithms adapt to new constraints

**Safety Warning:**
Incorrect vehicle class setting may result in suboptimal navigation performance or inappropriate constraint application.

### AHRS View System

#### get_view()

```cpp
AP_AHRS_View *get_view() const
```

**Description:**
Returns a pointer to the associated AP_AHRS_View object if one has been created for this AHRS instance. Views provide alternative attitude representations with different orientations or filtering.

**AHRS View Applications:**
- **Gimbal Control**: Camera stabilization with independent orientation
- **Display Systems**: Artificial horizon with pilot-specific orientation
- **Sensor Calibration**: Alternative reference frames for calibration
- **Multi-Perspective Analysis**: Different attitude representations simultaneously

**Return Value:**
Pointer to AP_AHRS_View object, or nullptr if no view created

**Thread Safety:** Read-only operation, safe for concurrent access.

**Performance:** O(1) pointer access, <1µs execution time.

**Usage Note:**
Views are created using create_view() method and maintained as separate attitude solutions with potential rotation offsets.

**See Also:** `create_view()` for creating new view instances

#### get_yaw_estimator()

```cpp
const EKFGSF_yaw *get_yaw_estimator() const
```

**Description:**
Provides access to the Extended Kalman Filter Gaussian Sum Filter (EKF-GSF) yaw estimator, which maintains multiple yaw hypotheses to handle yaw initialization and recovery from compass failures.

**EKF-GSF Yaw Estimation Concept:**

**Gaussian Sum Filter Approach:**
- Maintains multiple parallel yaw estimates (typically 5-7 hypotheses)
- Each hypothesis assumes different initial yaw values
- Weights hypotheses based on consistency with GPS velocity
- Converges to most likely yaw solution over time

**Compass-Independent Operation:**
- Functions without magnetometer input
- Uses GPS velocity vector for yaw observability
- Requires sufficient vehicle motion for convergence
- Provides backup yaw reference for compass failures

**Use Cases and Benefits:**

**Yaw Initialization:**
- Rapid yaw acquisition after EKF reset
- Eliminates need for manual compass calibration in some scenarios
- Reduces initialization time in GPS-rich environments

**Compass Failure Recovery:**
- Automatic fallback when compass reliability degrades
- Maintains navigation capability during magnetic interference
- Enables flight continuation with degraded sensors

**Performance Characteristics:**
- **Convergence Time**: 30-60 seconds with adequate motion
- **Accuracy**: Typically within 5-10° of true heading
- **Motion Requirements**: >3 m/s ground speed for reliable operation
- **GPS Dependency**: Requires good GPS velocity accuracy

**Estimator Data Access:**
```cpp
const EKFGSF_yaw *yaw_est = ahrs.get_yaw_estimator();
if (yaw_est != nullptr) {
    float yaw_rad, yaw_variance;
    bool yaw_valid = yaw_est->getYawData(yaw_rad, yaw_variance);
    if (yaw_valid) {
        // Use compass-independent yaw estimate
    }
}
```

**Return Value:**
Pointer to EKFGSF_yaw estimator, or nullptr if unavailable

**Thread Safety:** Read-only access, safe for concurrent use.

**Performance:** O(1) pointer access, <1µs execution time.

**Availability Note:**
GSF yaw estimator is typically available when EKF3 is active and sufficient GPS motion is available for yaw observability. Not all AHRS backends support GSF yaw estimation.

**Motion Warning:**
GSF yaw estimates require vehicle motion for accuracy. Stationary or very slow-moving vehicles may not provide reliable yaw estimates from this method.

---

## Backend Architecture

### AP_AHRS_Backend Abstract Base Class

The `AP_AHRS_Backend` class defines the common interface that all AHRS estimation algorithms must implement. This abstraction enables the main AHRS system to seamlessly switch between different estimation methods while maintaining consistent API behavior.

#### Core Backend Interface

##### update()

```cpp
virtual void update() = 0
```

**Description:**
Pure virtual method that must be implemented by all backends to perform their core estimation update. This method is called by the main AHRS system at the configured update rate.

**Implementation Requirements:**
- Update internal state estimation algorithms
- Process latest sensor measurements
- Update attitude, position, and velocity estimates
- Set health status and error flags
- Populate the Estimates structure with latest results

**Thread Safety:** Implementation-dependent, but typically not thread-safe.

**Performance Requirements:** Must complete within allocated time budget (typically <2.5ms).

##### reset()

```cpp
virtual void reset() = 0
```

**Description:**
Pure virtual method to reset the backend to initial state. Called when a system reset is required or when switching between backends.

**Implementation Requirements:**
- Clear all internal state variables
- Reset estimation algorithms to initial conditions
- Invalidate previous estimates
- Prepare for reinitialization with new sensor data

##### Estimates Structure

```cpp
struct Estimates {
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    Matrix3f dcm_matrix;
    Vector3f gyro_estimate;
    Vector3f gyro_drift;
    // ... additional state variables
};
```

**Description:**
Standard structure used by all backends to report their current state estimates. The main AHRS system copies from this structure to provide unified access.

**Thread Safety:** Backends must ensure atomic updates to prevent partial state corruption.

---

## Attitude Estimation Backends

### AP_AHRS_DCM - Direction Cosine Matrix Backend

The DCM backend provides a robust, low-computational-cost attitude estimation solution based on Direction Cosine Matrix algorithms. It serves as both a standalone AHRS solution and as a fallback for more complex backends.

#### Algorithm Overview

**Mathematical Foundation:**
The DCM algorithm maintains a 3×3 orthogonal matrix representing vehicle orientation. The algorithm corrects for gyroscope drift using accelerometer and magnetometer feedback through PI control loops.

**Key Features:**
- Gyroscope integration for high-rate attitude updates
- Accelerometer-based roll/pitch correction
- Magnetometer-based yaw correction
- GPS velocity-based yaw correction when available
- Configurable gain scheduling for different flight phases

#### Core Methods

##### Constructor

```cpp
AP_AHRS_DCM(AP_Float &kp_yaw, AP_Float &kp, AP_Float &gps_gain, 
           AP_Float &beta, AP_Enum<GPSUse> &gps_use, AP_Int8 &gps_minsats)
```

**Description:**
Constructs the DCM backend with parameter references for real-time tuning capability.

**Parameters:**
- `kp_yaw`: Proportional gain for yaw correction loop
- `kp`: Proportional gain for roll/pitch correction loops  
- `gps_gain`: GPS velocity feedback gain for yaw correction
- `beta`: Accelerometer feedback strength
- `gps_use`: GPS usage configuration
- `gps_minsats`: Minimum satellites required for GPS corrections

##### matrix_update()

```cpp
void matrix_update(float _G_Dt)
```

**Description:**
Core DCM matrix integration step using gyroscope measurements.

**Parameters:**
- `_G_Dt`: Integration time step in seconds

**Algorithm Steps:**
1. Read current gyroscope measurements
2. Apply gyroscope drift corrections
3. Create skew-symmetric matrix from corrected gyro rates
4. Integrate DCM matrix using matrix exponential approximation
5. Enforce orthogonality constraints

##### normalize()

```cpp
void normalize()
```

**Description:**
Maintains DCM matrix orthogonality through Gram-Schmidt orthogonalization process.

**Orthogonality Enforcement:**
- Ensures all rows are unit vectors
- Maintains perpendicularity between rows
- Corrects numerical drift in matrix elements

##### drift_correction()

```cpp
void drift_correction(float deltat)
```

**Description:**
Applies accelerometer and magnetometer feedback to correct gyroscope drift estimation.

**Correction Sources:**
- **Accelerometer**: Provides gravity vector for roll/pitch reference
- **Magnetometer**: Provides magnetic north reference for yaw correction
- **GPS Velocity**: Cross-track velocity used for additional yaw reference

**Performance Characteristics:**
- **CPU Usage**: 2-5% on typical flight controller
- **Memory**: ~100 bytes for state variables
- **Update Rate**: Supports up to 8kHz gyro integration
- **Accuracy**: Typically 1-3° RMS in good conditions

### AP_AHRS_External - Third-Party Integration Backend

The External backend enables integration with third-party AHRS systems, allowing ArduPilot to use attitude estimates from specialized hardware or software systems while maintaining full autopilot functionality.

#### Integration Capabilities

**Supported External Systems:**
- Commercial AHRS/INS units (VectorNav, LORD Microstrain, etc.)
- Custom attitude estimation software
- Specialized sensor fusion systems
- Research and development platforms

**Communication Interfaces:**
- MAVLink ATTITUDE and GLOBAL_POSITION_INT messages
- Custom serial protocols
- SPI/I2C for direct hardware integration
- UDP/TCP for networked systems

#### Core Methods

##### update()

```cpp
void update() override
```

**Description:**
Processes external attitude data and validates it for use by the autopilot system.

**Validation Process:**
1. Check message age and validity
2. Verify attitude data is within reasonable bounds
3. Monitor for sudden jumps or discontinuities
4. Apply coordinate frame transformations if needed
5. Update health status based on data quality

##### consume_data()

```cpp
void consume_data(const mavlink_attitude_t &attitude_msg)
```

**Description:**
Processes incoming MAVLink attitude messages from external systems.

**Parameters:**
- `attitude_msg`: MAVLink ATTITUDE message containing roll, pitch, yaw, and rates

**Data Processing:**
- Extract Euler angles and angular rates
- Convert to ArduPilot coordinate conventions
- Apply timestamp validation
- Update internal state estimates

##### set_external_ahrs_estimate()

```cpp
void set_external_ahrs_estimate(float roll, float pitch, float yaw, 
                               const Vector3f &gyro)
```

**Description:**
Direct interface for setting attitude estimates from external systems.

**Parameters:**
- `roll`: Roll angle in radians
- `pitch`: Pitch angle in radians
- `yaw`: Yaw angle in radians  
- `gyro`: Angular velocity vector in rad/s

**Thread Safety:** Includes internal synchronization for multi-threaded access.

#### Communication Protocol Support

**MAVLink Integration:**
```cpp
// Typical external AHRS MAVLink setup
void handle_external_attitude(const mavlink_attitude_t &msg) {
    external_ahrs.consume_data(msg);
}

void handle_external_position(const mavlink_global_position_int_t &msg) {
    Location pos;
    pos.lat = msg.lat;
    pos.lng = msg.lon;
    pos.alt = msg.alt;
    external_ahrs.set_position(pos);
}
```

**Custom Serial Protocol:**
```cpp
// Example custom protocol handler
void parse_external_attitude_packet(const uint8_t *buffer, uint16_t length) {
    if (validate_packet_checksum(buffer, length)) {
        float roll = extract_float(buffer, 4);
        float pitch = extract_float(buffer, 8);
        float yaw = extract_float(buffer, 12);
        Vector3f gyro = extract_vector3f(buffer, 16);
        
        external_ahrs.set_external_ahrs_estimate(roll, pitch, yaw, gyro);
    }
}
```

#### Health Monitoring and Failover

**Data Validation Criteria:**
- Message timeout detection (typically 100-500ms)
- Attitude rate limiting (prevents sudden jumps)
- Coordinate frame consistency checking
- Sensor fusion cross-validation

**Failover Behavior:**
When external data becomes unavailable or invalid:
1. Log failover event with reason
2. Switch to backup AHRS backend (typically DCM)
3. Continue operation with degraded performance warning
4. Monitor for external system recovery

**Performance Characteristics:**
- **Latency**: Depends on external system (~10-50ms typical)
- **Update Rate**: Limited by external system data rate
- **CPU Usage**: Minimal (~1% for data processing)
- **Accuracy**: Depends entirely on external system quality

### AP_AHRS_SIM - Simulation Backend

The Simulation backend provides perfect attitude information from the SITL (Software In The Loop) physics engine, enabling accurate testing and development of autopilot algorithms without requiring physical hardware.

#### Simulation Integration

**SITL Interface:**
The SIM backend directly accesses the SITL state variables to provide:
- Perfect attitude without sensor noise
- Accurate position and velocity information
- Controllable sensor failure modes
- Reproducible test conditions

**Key Features:**
- Zero estimation error (truth data from physics engine)
- Configurable sensor noise and bias injection
- Failure mode simulation for testing
- Perfect timing synchronization with simulation

#### Core Methods

##### update()

```cpp
void update() override
```

**Description:**
Retrieves current vehicle state from SITL simulation and formats it for AHRS consumption.

**Data Sources:**
- **Attitude**: Direct DCM from physics engine
- **Position**: Perfect GPS coordinates from simulation
- **Velocity**: Ground truth velocity vectors
- **Angular Rates**: True angular velocity from physics model

##### get_position()

```cpp
bool get_position(Location &loc) const override
```

**Description:**
Returns perfect position information from simulation without GPS noise or latency.

**Simulation Benefits:**
- No GPS signal loss or multipath errors
- Perfect position accuracy for algorithm testing
- Controllable position noise injection for robustness testing

##### wind_estimate()

```cpp
bool wind_estimate(Vector3f &wind) const override
```

**Description:**
Returns the true wind vector from the simulation environment.

**Wind Simulation:**
- Perfect wind knowledge for testing wind algorithms
- Configurable wind models (constant, turbulence, thermal)
- Validation of wind estimation algorithm performance against truth

#### Testing and Validation Applications

**Algorithm Development:**
```cpp
// Compare estimated vs true attitude in SITL
void validate_attitude_estimation() {
    Vector3f sim_attitude = ahrs_sim.get_true_attitude();
    Vector3f estimated_attitude = ahrs_primary.get_attitude();
    Vector3f attitude_error = sim_attitude - estimated_attitude;
    
    // Log error for performance analysis
    log_attitude_error(attitude_error);
}
```

**Sensor Failure Testing:**
```cpp
// Simulate GPS failure during flight
void test_gps_failure_response() {
    sitl->gps_disable();  // Cut GPS signal
    
    // Monitor AHRS response to GPS loss
    bool healthy_before = ahrs.healthy();
    delay(5000);  // 5 second GPS outage
    bool healthy_after = ahrs.healthy();
    
    sitl->gps_enable();  // Restore GPS
}
```

**Performance Characteristics:**
- **Accuracy**: Perfect (truth data from physics)
- **Latency**: Zero (direct memory access)
- **Update Rate**: Matches simulation timestep (typically 400Hz)
- **CPU Usage**: Minimal (<1% of simulation overhead)

---

## AHRS View System

### AP_AHRS_View Class

The AHRS View system provides alternative attitude representations with different orientations, enabling applications like gimbal control, display systems, and multi-perspective analysis.

#### Constructor

```cpp
AP_AHRS_View(AP_AHRS &ahrs, enum Rotation rotation, float pitch_trim_deg=0)
```

**Description:**
Creates an attitude view with specified rotation and pitch trim relative to the main AHRS solution.

**Parameters:**
- `ahrs`: Reference to parent AHRS instance
- `rotation`: Rotation transformation to apply (from ROTATION_* enum)
- `pitch_trim_deg`: Additional pitch trim in degrees (default: 0)

**Rotation Types:**
Common rotations include:
- `ROTATION_NONE`: No rotation (0°)
- `ROTATION_YAW_90`: 90° yaw rotation
- `ROTATION_PITCH_180`: 180° pitch flip
- `ROTATION_ROLL_180_YAW_90`: Combined roll and yaw rotation

#### Core Methods

##### update()

```cpp
void update()
```

**Description:**
Updates the view's attitude based on the parent AHRS attitude and applied transformations.

**Update Process:**
1. Get current attitude from parent AHRS
2. Apply rotation transformation
3. Apply pitch trim correction
4. Calculate trigonometric values
5. Update derived attitude representations

**Performance:** Should be called at same rate as parent AHRS for consistency.

##### get_rotation_body_to_ned()

```cpp
const Matrix3f &get_rotation_body_to_ned() const
```

**Description:**
Returns the DCM for this view, incorporating the rotation and trim corrections.

**Mathematical Transformation:**
```
View_DCM = Parent_DCM × Rotation_Matrix × Trim_Matrix
```

##### get_quat_body_to_ned()

```cpp
void get_quat_body_to_ned(Quaternion &quat) const
```

**Description:**
Converts the view's DCM to quaternion representation.

**Parameters:**
- `quat`: [out] Quaternion representing view attitude

#### Trigonometric Accessors

```cpp
float cos_roll() const;    // Cosine of view roll angle
float sin_roll() const;    // Sine of view roll angle
float cos_pitch() const;   // Cosine of view pitch angle
float sin_pitch() const;   // Sine of view pitch angle
float cos_yaw() const;     // Cosine of view yaw angle
float sin_yaw() const;     // Sine of view yaw angle
```

**Description:**
Pre-computed trigonometric functions for the view's attitude, following the same optimization pattern as the main AHRS class.

#### Coordinate Transformations

##### earth_to_body2D()

```cpp
Vector2f earth_to_body2D(const Vector2f &ef_vector) const
```

**Description:**
Transforms a 2D vector from Earth frame to the view's body frame.

**Parameters:**
- `ef_vector`: Vector in Earth frame (North, East)

**Return Value:**
Vector in view body frame (Forward, Right)

##### body_to_earth2D()

```cpp
Vector2f body_to_earth2D(const Vector2f &bf) const
```

**Description:**
Transforms a 2D vector from the view's body frame to Earth frame.

**Parameters:**
- `bf`: Vector in view body frame (Forward, Right)

**Return Value:**
Vector in Earth frame (North, East)

#### Usage Examples

**Gimbal Control Application:**
```cpp
// Create view for camera gimbal with 180° roll flip
AP_AHRS_View gimbal_view(ahrs, ROTATION_ROLL_180, 0);

void update_gimbal_stabilization() {
    gimbal_view.update();
    
    // Get stabilized attitude for gimbal
    float stabilized_roll = gimbal_view.get_roll_rad();
    float stabilized_pitch = gimbal_view.get_pitch_rad();
    
    // Send to gimbal controller
    gimbal.set_attitude_target(stabilized_roll, stabilized_pitch);
}
```

**Multi-Display System:**
```cpp
// Create views for pilot and co-pilot displays
AP_AHRS_View pilot_view(ahrs, ROTATION_NONE, 0);
AP_AHRS_View copilot_view(ahrs, ROTATION_YAW_180, 0);  // Facing backwards

void update_attitude_displays() {
    pilot_view.update();
    copilot_view.update();
    
    // Update primary attitude display
    primary_display.set_attitude(pilot_view.get_roll_rad(), 
                               pilot_view.get_pitch_rad(),
                               pilot_view.get_yaw_rad());
    
    // Update secondary attitude display  
    secondary_display.set_attitude(copilot_view.get_roll_rad(),
                                 copilot_view.get_pitch_rad(), 
                                 copilot_view.get_yaw_rad());
}
```

---

## Thread Safety and Concurrency

### Semaphore Protection

The AP_AHRS system uses HAL semaphores to ensure thread-safe access to attitude data in multi-threaded environments.

#### Primary Semaphore (_rsem)

```cpp
HAL_Semaphore _rsem;
```

**Protection Scope:**
- All attitude state variables (roll, pitch, yaw)
- Trigonometric values (sin/cos functions)
- Position and velocity estimates
- Backend state copying operations

**Usage Pattern:**
```cpp
// Internal AHRS update (automatic protection)
void AP_AHRS::update() {
    WITH_SEMAPHORE(_rsem);  // Automatic lock/unlock
    
    // Update backends
    update_backend();
    
    // Copy estimates
    copy_estimates_from_backend();
    
    // Update derived values
    update_trig();
}

// External access (manual protection when needed)
void get_attitude_with_lock() {
    WITH_SEMAPHORE(ahrs._rsem);
    float roll = ahrs.roll;
    float pitch = ahrs.pitch;
    float yaw = ahrs.yaw;
    // Use attitude values safely
}
```

#### Thread Safety Guidelines

**Safe Operations (No Locking Required):**
- Reading single float values (roll, pitch, yaw)
- Accessing pre-computed trigonometric functions
- Calling most getter methods (internally protected)

**Unsafe Operations (Manual Locking Required):**
- Reading multiple related values atomically
- Copying complex structures
- Extended calculations using AHRS data

**Best Practices:**
```cpp
// GOOD: Single value reads are atomic
float current_roll = ahrs.roll;

// GOOD: Getter methods are internally protected
Vector3f velocity;
bool valid = ahrs.get_velocity_NED(velocity);

// BAD: Multiple reads may be inconsistent
float roll = ahrs.roll;
// ... other code that may trigger AHRS update
float pitch = ahrs.pitch; // May be from different update cycle

// GOOD: Atomic multi-value read
void get_consistent_attitude(float &roll, float &pitch, float &yaw) {
    WITH_SEMAPHORE(ahrs._rsem);
    roll = ahrs.roll;
    pitch = ahrs.pitch;
    yaw = ahrs.yaw;
}
```

#### Performance Considerations

**Lock Contention:**
- AHRS update thread holds lock for 100-500µs typical
- Reader threads may block briefly during updates
- Design algorithms to minimize lock hold time

**Lock-Free Access:**
- Single primitive reads (float, int) are typically atomic
- Pre-computed values updated atomically by update thread
- Minimize need for extended lock periods

---

## Mathematical Foundations

### Coordinate Frame Definitions

#### Body Frame (Vehicle-Fixed)
- **X-axis**: Forward (nose direction)
- **Y-axis**: Right (starboard direction)  
- **Z-axis**: Down (through vehicle bottom)
- **Origin**: Vehicle center of gravity

#### NED Frame (Earth-Fixed)
- **X-axis**: North (true or magnetic)
- **Y-axis**: East (90° clockwise from north)
- **Z-axis**: Down (toward Earth center)
- **Origin**: Arbitrary Earth-fixed point

#### Attitude Representations

**Euler Angles (φ, θ, ψ):**
```
Roll (φ):   Rotation about X-axis (longitudinal)
Pitch (θ):  Rotation about Y-axis (lateral)
Yaw (ψ):    Rotation about Z-axis (vertical)
```

**Rotation Sequence:** Z-Y-X (Yaw-Pitch-Roll)
```
R_total = R_z(ψ) × R_y(θ) × R_x(φ)
```

**Direction Cosine Matrix:**
```
         [  cos(θ)cos(ψ)                    cos(θ)sin(ψ)                   -sin(θ)     ]
R_BN =   [sin(φ)sin(θ)cos(ψ)-cos(φ)sin(ψ)  sin(φ)sin(θ)sin(ψ)+cos(φ)cos(ψ)  sin(φ)cos(θ)]
         [cos(φ)sin(θ)cos(ψ)+sin(φ)sin(ψ)  cos(φ)sin(θ)sin(ψ)-sin(φ)cos(ψ)  cos(φ)cos(θ)]
```

**Quaternion Representation:**
```
q = [w, x, y, z] where:
w = cos(θ/2)cos(φ/2)cos(ψ/2) + sin(θ/2)sin(φ/2)sin(ψ/2)
x = sin(θ/2)cos(φ/2)cos(ψ/2) - cos(θ/2)sin(φ/2)sin(ψ/2)
y = cos(θ/2)sin(φ/2)cos(ψ/2) + sin(θ/2)cos(φ/2)sin(ψ/2)
z = cos(θ/2)cos(φ/2)sin(ψ/2) - sin(θ/2)sin(φ/2)cos(ψ/2)
```

### Sensor Fusion Mathematics

#### DCM Algorithm

**Matrix Update Equation:**
```
Ṙ = R × Ω
```
Where Ω is the skew-symmetric matrix of angular velocity:
```
     [  0    -ωz   ωy ]
Ω =  [ ωz    0   -ωx ]
     [-ωy   ωx    0  ]
```

**Discrete Integration:**
```
R(t+Δt) = R(t) × exp(Ω×Δt) ≈ R(t) × (I + Ω×Δt)
```

**Drift Correction:**
```
ω_corrected = ω_gyro + ω_integral + ω_proportional
```

Where:
- `ω_integral`: Integral term from accumulated error
- `ω_proportional`: Proportional term from current error

#### Extended Kalman Filter

**State Vector:**
```
x = [q0, q1, q2, q3, δv_N, δv_E, δv_D, δp_N, δp_E, δp_D, gyro_bias, accel_bias, ...]
```

**Prediction Step:**
```
x̂(k|k-1) = f(x̂(k-1|k-1), u(k))
P(k|k-1) = F(k)P(k-1|k-1)F(k)ᵀ + Q(k)
```

**Update Step:**
```
K(k) = P(k|k-1)H(k)ᵀ[H(k)P(k|k-1)H(k)ᵀ + R(k)]⁻¹
x̂(k|k) = x̂(k|k-1) + K(k)[z(k) - h(x̂(k|k-1))]
P(k|k) = [I - K(k)H(k)]P(k|k-1)
```

---

## Performance Characteristics

### Timing Requirements

| Operation | Typical Duration | Maximum Acceptable | Frequency |
|-----------|-----------------|-------------------|-----------|
| AHRS Update | 100-500µs | 2.5ms | 50-400Hz |
| Backend Update | 50-200µs | 1ms | 50-400Hz |
| Attitude Read | <1µs | 10µs | Up to 8kHz |
| Position Read | 1-5µs | 50µs | 1-100Hz |

### Memory Usage

| Component | RAM Usage | Flash Usage | Notes |
|-----------|-----------|-------------|-------|
| Main AHRS | 500-1000 bytes | 15-25KB | Includes all backends |
| DCM Backend | 200-300 bytes | 8-12KB | Standalone operation |
| EKF Backend | 2-5KB | 25-40KB | Full navigation solution |
| View System | 100-200 bytes | 2-4KB | Per view instance |

### CPU Utilization

**Typical Load (400Hz Update):**
- DCM Algorithm: 3-5% CPU
- EKF2/EKF3: 8-15% CPU
- External Backend: <1% CPU
- SITL Backend: <1% CPU

**Optimization Guidelines:**
- Use pre-computed trigonometric values
- Minimize floating-point operations in critical paths
- Cache frequently accessed values
- Avoid memory allocation in update loops

---

## Safety-Critical Guidelines

### Pre-Flight Validation

**AHRS Health Checks:**
```cpp
bool validate_ahrs_preflight() {
    // Check initialization status
    if (!ahrs.initialised()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "AHRS not initialized");
        return false;
    }
    
    // Verify attitude is reasonable
    if (fabsf(ahrs.roll) > radians(45) || fabsf(ahrs.pitch) > radians(45)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Extreme attitude detected");
        return false;
    }
    
    // Check for consistent estimates across backends
    if (!check_attitude_consistency()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Attitude estimates inconsistent");
        return false;
    }
    
    // Verify position is valid if GPS required
    Location pos;
    if (requires_gps() && !ahrs.get_location(pos)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "GPS position required but unavailable");
        return false;
    }
    
    return true;
}
```

### Runtime Monitoring

**Attitude Monitoring:**
```cpp
void monitor_attitude_health() {
    // Check for attitude rate limits
    Vector3f gyro = ahrs.get_gyro();
    if (gyro.length() > MAX_GYRO_RATE) {
        trigger_attitude_failure_response();
    }
    
    // Monitor attitude estimation error
    float attitude_error = ahrs.get_error_rp();
    if (attitude_error > MAX_ATTITUDE_ERROR) {
        reduce_control_authority();
    }
    
    // Check backend health
    if (!ahrs.healthy()) {
        initiate_backend_failover();
    }
}
```

### Failsafe Integration

**AHRS Failure Response:**
```cpp
void handle_ahrs_failure() {
    // Log failure for post-flight analysis
    Log_Write_Error(ERROR_SUBSYSTEM_AHRS, ERROR_CODE_AHRS_FAILURE);
    
    // Reduce vehicle capabilities
    disable_autonomous_modes();
    limit_attitude_control_authority();
    
    // Switch to emergency control mode
    if (manual_control_available()) {
        force_manual_mode();
    } else {
        initiate_emergency_landing();
    }
    
    // Notify ground control
    gcs().send_text(MAV_SEVERITY_CRITICAL, "AHRS failure - emergency mode active");
}
```

### Data Validation

**Input Validation:**
```cpp
bool validate_attitude_data(float roll, float pitch, float yaw) {
    // Check for NaN or infinite values
    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
        return false;
    }
    
    // Verify angles are within reasonable bounds
    if (fabsf(roll) > M_PI || fabsf(pitch) > M_PI_2 || fabsf(yaw) > M_PI) {
        return false;
    }
    
    // Check rate of change
    static float last_roll, last_pitch, last_yaw;
    float dt = get_delta_time();
    
    if (dt > 0) {
        float roll_rate = fabsf(roll - last_roll) / dt;
        float pitch_rate = fabsf(pitch - last_pitch) / dt;
        float yaw_rate = fabsf(yaw - last_yaw) / dt;
        
        if (roll_rate > MAX_ATTITUDE_RATE || pitch_rate > MAX_ATTITUDE_RATE || 
            yaw_rate > MAX_ATTITUDE_RATE) {
            return false;
        }
    }
    
    last_roll = roll;
    last_pitch = pitch;
    last_yaw = yaw;
    
    return true;
}
```

---

## Usage Examples

### Basic AHRS Usage

```cpp
#include "AP_AHRS.h"

// Global AHRS instance (singleton)
extern AP_AHRS ahrs;

void setup() {
    // AHRS initialization handled by main vehicle setup
    // Verify AHRS is ready
    while (!ahrs.initialised()) {
        delay(100);
    }
    
    // Set vehicle-specific parameters
    ahrs.set_vehicle_class(AP_AHRS::VehicleClass::COPTER);
    ahrs.set_fly_forward(false);  // Omnidirectional capability
}

void loop() {
    // Update AHRS (typically called from main scheduler)
    ahrs.update();
    
    // Access attitude information
    float roll_deg = degrees(ahrs.roll);
    float pitch_deg = degrees(ahrs.pitch); 
    float yaw_deg = degrees(ahrs.yaw);
    
    // Use in control system
    attitude_controller(roll_deg, pitch_deg, yaw_deg);
}
```

### Navigation Integration

```cpp
void navigate_to_waypoint(const Location &target) {
    // Get current position
    Location current_pos;
    if (!ahrs.get_location(current_pos)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "No position available");
        return;
    }
    
    // Calculate navigation vectors
    float distance = current_pos.get_distance(target);
    float bearing = current_pos.get_bearing_to(target);
    
    // Get current velocity for feed-forward control
    Vector3f velocity_ned;
    if (ahrs.get_velocity_NED(velocity_ned)) {
        float ground_speed = velocity_ned.xy().length();
        float track_error = wrap_PI(bearing - ahrs.yaw);
        
        // Simple navigation controller
        float desired_yaw_rate = track_error * NAV_GAIN;
        set_yaw_rate_target(desired_yaw_rate);
    }
}
```

### Wind-Compensated Flight

```cpp
void fly_with_wind_compensation() {
    Vector3f wind;
    Vector3f velocity;
    
    if (ahrs.wind_estimate(wind) && ahrs.get_velocity_NED(velocity)) {
        // Calculate air-relative velocity
        Vector3f air_velocity = velocity - wind;
        float airspeed = air_velocity.length();
        
        // Wind compensation for waypoint navigation
        Vector2f desired_ground_track = calculate_desired_track();
        Vector2f required_air_track = desired_ground_track - wind.xy();
        
        // Set control targets
        float required_heading = atan2f(required_air_track.y, required_air_track.x);
        set_heading_target(required_heading);
        
        // Airspeed control with wind consideration
        float target_ground_speed = get_target_ground_speed();
        float headwind_component = -wind.xy().dot(desired_ground_track.normalized());
        float required_airspeed = target_ground_speed + headwind_component;
        
        set_airspeed_target(required_airspeed);
    }
}
```

### Multi-Backend Monitoring

```cpp
void monitor_backend_performance() {
    // Check primary backend health
    if (!ahrs.healthy()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Primary AHRS unhealthy");
        
        // Get backup estimates if available
        Vector3f secondary_attitude;
        if (ahrs.get_secondary_attitude(secondary_attitude)) {
            float attitude_diff = (Vector3f(ahrs.roll, ahrs.pitch, ahrs.yaw) - 
                                 secondary_attitude).length();
            
            if (attitude_diff > radians(10)) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Large attitude discrepancy: %.1f°", 
                               degrees(attitude_diff));
            }
        }
    }
    
    // Log performance metrics
    float attitude_error = ahrs.get_error_rp();
    float yaw_error = ahrs.get_error_yaw();
    
    if (attitude_error > radians(5) || yaw_error > radians(10)) {
        gcs().send_text(MAV_SEVERITY_INFO, "AHRS errors: att=%.1f° yaw=%.1f°",
                       degrees(attitude_error), degrees(yaw_error));
    }
}
```

### Gimbal Stabilization

```cpp
// Create stabilized view for gimbal control
AP_AHRS_View gimbal_view(ahrs, ROTATION_PITCH_270, 0);  // Camera pointing down

void update_gimbal_stabilization() {
    gimbal_view.update();
    
    // Get stabilized attitude
    float stabilized_roll = gimbal_view.get_roll_rad();
    float stabilized_pitch = gimbal_view.get_pitch_rad();
    float stabilized_yaw = gimbal_view.get_yaw_rad();
    
    // Convert to gimbal frame and send commands
    float gimbal_roll_target = -stabilized_roll;    // Compensate vehicle roll
    float gimbal_pitch_target = -stabilized_pitch;  // Compensate vehicle pitch
    
    gimbal_controller.set_attitude_target(gimbal_roll_target, gimbal_pitch_target, 
                                        stabilized_yaw);
    
    // Use pre-computed trig values for efficiency
    float cr = gimbal_view.cos_roll();
    float sr = gimbal_view.sin_roll();
    float cp = gimbal_view.cos_pitch();
    float sp = gimbal_view.sin_pitch();
    
    // Calculate stabilization matrix
    Matrix3f stabilization_matrix;
    stabilization_matrix.a = Vector3f(cp, 0, -sp);
    stabilization_matrix.b = Vector3f(sr*sp, cr, sr*cp);
    stabilization_matrix.c = Vector3f(cr*sp, -sr, cr*cp);
    
    gimbal_controller.set_stabilization_matrix(stabilization_matrix);
}
```

---

This completes the comprehensive AP_AHRS API Reference Documentation, providing detailed coverage of all public interfaces, mathematical foundations, performance characteristics, safety guidelines, and practical usage examples for the ArduPilot Attitude and Heading Reference System.
