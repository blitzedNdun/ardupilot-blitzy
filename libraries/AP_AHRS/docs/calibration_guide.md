# AP_AHRS Sensor Calibration Guide

## Overview

The ArduPilot AHRS (Attitude and Heading Reference System) requires precise sensor calibration to provide accurate attitude, heading, and position estimates for safe autonomous vehicle operation. This comprehensive guide provides step-by-step calibration procedures for all sensors integrated with the AHRS system, ensuring optimal performance and meeting the stringent accuracy requirements for safety-critical flight operations.

**Critical Safety Notice**: The AHRS system directly controls vehicle attitude and navigation. Improper calibration can result in vehicle loss, property damage, or injury. Always perform calibration procedures in a safe environment with adequate safety margins.

### System Requirements

- **Accuracy Targets**: <2° RMS attitude accuracy, <5m position accuracy (GPS-dependent)
- **Update Rates**: 50-400Hz attitude estimation, real-time sensor fusion
- **Sensor Integration**: Multi-sensor data fusion through Extended Kalman Filter algorithms
- **Safety Compliance**: Comprehensive pre-arm checks and health monitoring

## AHRS Calibration Architecture

The AHRS calibration system encompasses multiple sensor subsystems that must be individually calibrated and then validated as an integrated system:

```mermaid
graph TB
    subgraph "AHRS Calibration Framework"
        subgraph "Primary Sensors"
            A1[Inertial Measurement Unit<br/>Accelerometer + Gyroscope<br/>6-point or 1-point calibration]
            A2[Magnetometer/Compass<br/>Magnetic field calibration<br/>Interference compensation]
            A3[GNSS Receiver<br/>Position reference<br/>RTK base station setup]
            A4[Barometric Altimeter<br/>Pressure calibration<br/>Temperature compensation]
        end
        
        subgraph "Auxiliary Sensors"
            B1[Airspeed Sensor<br/>Static/dynamic pressure<br/>Calibration curves]
            B2[Optical Flow Sensor<br/>Visual odometry<br/>Distance scaling]
            B3[Rangefinder<br/>Distance measurement<br/>Surface detection]
        end
        
        subgraph "Calibration Validation"
            C1[Pre-arm Safety Checks<br/>Sensor health validation]
            C2[EKF Innovation Monitoring<br/>Fusion consistency checks]
            C3[Performance Assessment<br/>Accuracy measurements]
            C4[In-flight Validation<br/>Real-time monitoring]
        end
        
        subgraph "Integration Parameters"
            D1[Board Orientation<br/>AHRS_ORIENTATION]
            D2[Sensor Alignment<br/>AHRS_TRIM_X/Y/Z]
            D3[Fusion Weights<br/>AHRS_GPS_GAIN/YAW_P]
            D4[Health Thresholds<br/>Innovation limits]
        end
    end
    
    A1 --> C1
    A2 --> C1
    A3 --> C2
    A4 --> C2
    B1 --> C3
    B2 --> C3
    B3 --> C4
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
```

## 1. Pre-Calibration Setup and Safety

### 1.1 Safety Environment Requirements

**⚠️ CRITICAL SAFETY REQUIREMENTS**:
- Conduct calibration procedures in an open area away from people and property
- Ensure flight controller is powered by stable power source (not USB for final validation)
- Remove propellers during all calibration procedures
- Verify emergency stop procedures before beginning
- Have backup flight controller available if calibration fails

### 1.2 Required Equipment

#### Ground Control Station Setup
- **Mission Planner** (Windows) - Recommended for comprehensive calibration features
- **QGroundControl** (Cross-platform) - Alternative with basic calibration support
- **MAVProxy** (Command line) - Advanced users and automation scripts

#### Calibration Hardware
- **Level Surface**: Precision level or smartphone level app (±0.1° accuracy)
- **Compass Calibration Stand**: Non-magnetic rotation device or manual rotation
- **GPS Testing Location**: Clear sky view, minimal multipath interference
- **Environmental Monitoring**: Temperature and humidity sensors for conditions recording

### 1.3 Initial System Configuration

#### Flight Controller Orientation Setup
Before calibrating individual sensors, establish the correct board orientation:

```cpp
/**
 * @brief Board Orientation Configuration
 * @details AHRS_ORIENTATION parameter defines flight controller mounting angle
 * 
 * Common orientations:
 * - 0: None (standard mounting)
 * - 2: Yaw 90° (rotated 90° clockwise)
 * - 4: Yaw 180° (rotated 180°)
 * - 8: Roll 180° (upside down)
 * 
 * @warning Incorrect orientation will cause immediate flight control instability
 */
AHRS_ORIENTATION = 0;  // Set based on actual mounting orientation
```

#### Parameter Backup
Always backup existing parameters before calibration:
```bash
# Using MAVProxy command line
param save /backup/parameters_pre_calibration.parm

# Using Mission Planner
# Config/Tuning → Full Parameter Tree → Save to File
```

## 2. Accelerometer Calibration

### 2.1 Accelerometer Theory and Requirements

The accelerometer measures specific force (acceleration minus gravity) in the vehicle body frame. Proper calibration compensates for:
- **Bias Errors**: Zero-point offsets in each axis
- **Scale Factor Errors**: Gain variations between axes
- **Cross-axis Coupling**: Sensitivity of one axis to acceleration in another
- **Temperature Variations**: Thermal drift compensation

#### Accuracy Requirements
- **Bias Stability**: <0.5 mg (0.005 m/s²) over operating temperature range
- **Scale Factor**: ±0.5% accuracy across ±16g measurement range
- **Cross-axis Error**: <1% coupling between orthogonal axes
- **Temperature Coefficient**: <0.02 mg/°C drift rate

### 2.2 Six-Point Accelerometer Calibration (Recommended)

The six-point calibration procedure provides optimal accuracy by measuring acceleration in all six cardinal directions (+X, -X, +Y, -Y, +Z, -Z).

#### 2.2.1 Calibration Procedure

**Step 1: Initial Setup**
```bash
# Connect to vehicle via ground control station
# Navigate to: Initial Setup → Mandatory Hardware → Accel Calibration
# Or via parameter: INS_ACCSCAL_0 through INS_ACCOFFS_Z
```

**Step 2: Level Positioning**
1. Place vehicle on level surface with standard orientation (nose forward)
2. Verify level using precision level (±0.1° accuracy required)
3. Allow IMU temperature to stabilize (5-10 minutes minimum)
4. Initiate calibration through ground control station

**Step 3: Six-Point Measurement Sequence**

| Position | Vehicle Orientation | Gravity Vector | Duration |
|----------|-------------------|----------------|-----------|
| **Position 1** | Level (normal flight attitude) | Down through Z-axis | 5-10 seconds |
| **Position 2** | Left side down (90° roll) | Down through Y-axis | 5-10 seconds |
| **Position 3** | Nose down (90° pitch) | Down through X-axis | 5-10 seconds |
| **Position 4** | Right side down (-90° roll) | Up through Y-axis | 5-10 seconds |
| **Position 5** | Nose up (-90° pitch) | Up through X-axis | 5-10 seconds |
| **Position 6** | Inverted (180° roll) | Up through Z-axis | 5-10 seconds |

**Step 4: Data Collection Protocol**
```cpp
/**
 * @brief Accelerometer Calibration Data Collection
 * @details For each position, collect minimum 200 samples at 400Hz
 * 
 * Quality criteria:
 * - Standard deviation < 0.1 m/s² per axis
 * - No movement during collection period
 * - Stable temperature (±2°C variation maximum)
 */
for (uint8_t position = 0; position < 6; position++) {
    // Wait for user positioning
    gcs().send_text(MAV_SEVERITY_INFO, "Position vehicle for calibration point %u", position + 1);
    
    // Collect stable samples
    Vector3f accel_sum;
    uint16_t sample_count = 0;
    while (sample_count < MIN_CALIBRATION_SAMPLES) {
        Vector3f accel_sample = ins.get_accel(0);
        accel_sum += accel_sample;
        sample_count++;
        hal.scheduler->delay(2.5); // 400Hz sampling
    }
    
    // Store average for calibration calculation
    calibration_data[position] = accel_sum / sample_count;
}
```

#### 2.2.2 Calibration Algorithm

The six-point calibration solves for scale factors and offsets using least-squares fitting:

```cpp
/**
 * @brief Six-Point Accelerometer Calibration Algorithm
 * @details Calculates scale factors and offsets to minimize error
 * 
 * Mathematical model: a_corrected = S * (a_raw - O)
 * Where: S = scale factor matrix, O = offset vector
 * 
 * Target: |a_corrected| = 9.80665 m/s² (standard gravity)
 */
bool calculate_calibration_sixpoint(Vector3f samples[6], 
                                   Vector3f &offsets, 
                                   Vector3f &scale_factors) {
    const float GRAVITY = 9.80665f;
    
    // Calculate offsets (average of opposite pairs)
    offsets.x = (samples[2].x + samples[4].x) * 0.5f;  // +X and -X positions
    offsets.y = (samples[1].y + samples[3].y) * 0.5f;  // +Y and -Y positions  
    offsets.z = (samples[0].z + samples[5].z) * 0.5f;  // +Z and -Z positions
    
    // Calculate scale factors
    scale_factors.x = (samples[2].x - samples[4].x) * 0.5f / GRAVITY;
    scale_factors.y = (samples[1].y - samples[3].y) * 0.5f / GRAVITY;
    scale_factors.z = (samples[0].z - samples[5].z) * 0.5f / GRAVITY;
    
    // Validate calibration quality
    float max_error = 0.0f;
    for (uint8_t i = 0; i < 6; i++) {
        Vector3f corrected = scale_factors * (samples[i] - offsets);
        float magnitude_error = fabsf(corrected.length() - GRAVITY);
        max_error = MAX(max_error, magnitude_error);
    }
    
    return (max_error < 0.5f); // Accept if error < 0.5 m/s²
}
```

### 2.3 One-Point Accelerometer Calibration (Basic)

For rapid field calibration or when six-point calibration is not feasible:

#### 2.3.1 Procedure
1. Place vehicle in level flight position on stable surface
2. Ensure no vibration or movement during calibration
3. Calibration assumes scale factors are factory-accurate
4. Only calculates offset corrections for each axis

```cpp
/**
 * @brief Single-Point Accelerometer Calibration
 * @details Quick calibration assuming factory scale factors
 * @warning Less accurate than six-point calibration
 */
bool calculate_calibration_onepoint(Vector3f level_sample, Vector3f &offsets) {
    const float GRAVITY = 9.80665f;
    
    // Calculate offsets assuming level position
    offsets.x = level_sample.x;  // Should read 0 in level position
    offsets.y = level_sample.y;  // Should read 0 in level position
    offsets.z = level_sample.z - GRAVITY;  // Should read -9.81 m/s² down
    
    // Validate reasonable offset values
    return (offsets.length() < 2.0f); // Reject if offsets exceed 2 m/s²
}
```

### 2.4 Calibration Validation and Troubleshooting

#### 2.4.1 Post-Calibration Validation
```cpp
/**
 * @brief Accelerometer Calibration Validation
 * @details Verify calibration accuracy across multiple orientations
 */
bool validate_accel_calibration() {
    const float GRAVITY = 9.80665f;
    const float MAX_ERROR = 0.3f; // Maximum acceptable error in m/s²
    
    // Test multiple orientations
    float orientations[][3] = {
        {0, 0, -GRAVITY},    // Level
        {0, GRAVITY, 0},     // Nose down 90°
        {GRAVITY, 0, 0},     // Right side down 90°
        {0, -GRAVITY, 0},    // Nose up 90°
        {-GRAVITY, 0, 0},    // Left side down 90°
        {0, 0, GRAVITY}      // Inverted
    };
    
    for (uint8_t i = 0; i < 6; i++) {
        Vector3f expected(orientations[i][0], orientations[i][1], orientations[i][2]);
        Vector3f measured = get_corrected_accel_sample();
        float error = (measured - expected).length();
        
        if (error > MAX_ERROR) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "Accel calibration error: %.2f m/s² in position %u", 
                          error, i + 1);
            return false;
        }
    }
    
    return true;
}
```

#### 2.4.2 Common Calibration Issues

| Problem | Symptoms | Solution |
|---------|----------|----------|
| **High Vibration** | Calibration fails, inconsistent readings | Improve vibration isolation, check propeller balance |
| **Temperature Drift** | Calibration varies with temperature | Perform calibration at operational temperature |
| **Electrical Interference** | Erratic readings during calibration | Check power supply quality, EMI shielding |
| **Mechanical Stress** | Calibration changes after mounting | Verify secure mounting without frame stress |
| **Multiple IMU Conflict** | Inconsistent calibration between IMUs | Calibrate each IMU separately, check mounting alignment |

## 3. Magnetometer Calibration

### 3.1 Magnetometer Theory and Requirements

The magnetometer provides heading reference by measuring Earth's magnetic field. Calibration compensates for:
- **Hard Iron Effects**: Permanent magnetic fields from vehicle components
- **Soft Iron Effects**: Magnetic field distortion from ferromagnetic materials
- **Scale Factor Variations**: Sensitivity differences between measurement axes
- **Magnetic Declination**: Difference between magnetic and true north

#### 3.1.1 Magnetic Field Physics

Earth's magnetic field characteristics:
- **Field Strength**: 25-65 μT (0.25-0.65 Gauss) depending on geographic location
- **Inclination Angle**: 0° at magnetic equator to ±90° at magnetic poles
- **Declination Angle**: East/West offset from true north (±30° typical)
- **Secular Variation**: Annual change in magnetic field (~0.1° per year)

#### 3.1.2 Calibration Accuracy Requirements
- **Heading Accuracy**: <5° RMS in normal magnetic environments
- **Hard Iron Compensation**: <50 μT residual offset after calibration
- **Soft Iron Compensation**: <5% scale factor variation between axes
- **Temperature Stability**: <0.5°/°C heading drift over operational range

### 3.2 Comprehensive Magnetometer Calibration

#### 3.2.1 Pre-Calibration Environment Assessment

**Magnetic Environment Survey**:
```cpp
/**
 * @brief Magnetic Environment Assessment
 * @details Survey magnetic field strength and interference before calibration
 */
bool assess_magnetic_environment() {
    const float MIN_FIELD_STRENGTH = 100.0f;  // Minimum usable field in μT
    const float MAX_FIELD_STRENGTH = 1000.0f; // Maximum expected field in μT
    const float MAX_INTERFERENCE = 200.0f;    // Maximum acceptable interference
    
    Vector3f field_samples[100];
    float field_strength_avg = 0.0f;
    float field_strength_stddev = 0.0f;
    
    // Collect baseline field measurements
    for (uint8_t i = 0; i < 100; i++) {
        field_samples[i] = compass.get_field(0);
        field_strength_avg += field_samples[i].length();
        hal.scheduler->delay(10);
    }
    field_strength_avg /= 100.0f;
    
    // Calculate field strength variation
    for (uint8_t i = 0; i < 100; i++) {
        float deviation = field_samples[i].length() - field_strength_avg;
        field_strength_stddev += deviation * deviation;
    }
    field_strength_stddev = sqrtf(field_strength_stddev / 99.0f);
    
    // Environment assessment
    if (field_strength_avg < MIN_FIELD_STRENGTH) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Magnetic field too weak: %.0f μT", field_strength_avg);
        return false;
    }
    if (field_strength_avg > MAX_FIELD_STRENGTH) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Magnetic interference detected: %.0f μT", field_strength_avg);
        return false;
    }
    if (field_strength_stddev > MAX_INTERFERENCE) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Magnetic field instability: %.0f μT std dev", field_strength_stddev);
        return false;
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Magnetic environment acceptable: %.0f ± %.0f μT", 
                   field_strength_avg, field_strength_stddev);
    return true;
}
```

#### 3.2.2 Magnetometer Calibration Procedure

**Step 1: Calibration Setup**
1. **Location**: Open area away from metal structures, power lines, vehicles
2. **Minimum Distance**: 10 meters from large metal objects, 50 meters from power lines
3. **Environmental Conditions**: Stable temperature, no electronic interference
4. **Vehicle Preparation**: Remove metal tools, secure all components

**Step 2: Three-Dimensional Rotation Calibration**

The magnetometer calibration requires smooth rotation through all possible orientations to map the complete magnetic field distortion ellipsoid:

```cpp
/**
 * @brief Three-Dimensional Magnetometer Calibration
 * @details Collect magnetometer samples through complete 3D rotation
 * 
 * Calibration model: B_corrected = S * (B_raw - O)
 * Where: B_corrected = corrected field vector
 *        S = soft iron correction matrix (3x3)
 *        B_raw = raw magnetometer reading
 *        O = hard iron offset vector
 */
struct MagCalibration {
    Vector3f hard_iron_offset;    // Hard iron bias correction
    Matrix3f soft_iron_scale;     // Soft iron scale/rotation matrix
    float fitness;                // Calibration quality metric
    uint16_t sample_count;        // Number of calibration samples
};

bool perform_magnetometer_calibration(MagCalibration &cal_result) {
    const uint16_t MIN_SAMPLES = 300;     // Minimum samples for good calibration
    const uint16_t MAX_SAMPLES = 1000;    // Maximum samples to prevent memory issues
    const float MIN_FITNESS = 95.0f;     // Minimum acceptable calibration fitness %
    
    Vector3f mag_samples[MAX_SAMPLES];
    uint16_t sample_count = 0;
    uint32_t last_sample_time = AP_HAL::millis();
    
    gcs().send_text(MAV_SEVERITY_INFO, "Begin magnetometer calibration - rotate vehicle in all directions");
    
    // Data collection phase
    while (sample_count < MAX_SAMPLES) {
        uint32_t now = AP_HAL::millis();
        if (now - last_sample_time >= 50) { // 20Hz sampling rate
            Vector3f mag_field = compass.get_field(0);
            
            // Check for new orientation (avoid duplicate samples)
            bool new_orientation = true;
            for (uint16_t i = 0; i < sample_count; i++) {
                if ((mag_field - mag_samples[i]).length() < 10.0f) {
                    new_orientation = false;
                    break;
                }
            }
            
            if (new_orientation) {
                mag_samples[sample_count] = mag_field;
                sample_count++;
                
                // Progress feedback
                if (sample_count % 50 == 0) {
                    gcs().send_text(MAV_SEVERITY_INFO, "Calibration progress: %u samples collected", sample_count);
                }
            }
            
            last_sample_time = now;
        }
        
        // Check for minimum samples and user completion
        if (sample_count >= MIN_SAMPLES && check_calibration_complete()) {
            break;
        }
    }
    
    if (sample_count < MIN_SAMPLES) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Insufficient calibration samples: %u", sample_count);
        return false;
    }
    
    // Calculate calibration parameters
    if (!calculate_mag_calibration(mag_samples, sample_count, cal_result)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Calibration calculation failed");
        return false;
    }
    
    // Validate calibration quality
    if (cal_result.fitness < MIN_FITNESS) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Poor calibration quality: %.1f%%", cal_result.fitness);
        return false;
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Magnetometer calibration complete: %.1f%% fitness", cal_result.fitness);
    return true;
}
```

**Step 3: Calibration Algorithm Implementation**

```cpp
/**
 * @brief Magnetometer Calibration Algorithm
 * @details Uses ellipsoid fitting to determine hard and soft iron corrections
 */
bool calculate_mag_calibration(Vector3f samples[], uint16_t count, MagCalibration &result) {
    // Expected Earth magnetic field strength for validation
    const float EXPECTED_FIELD_STRENGTH = 450.0f; // μT (adjust for location)
    
    // Ellipsoid fitting algorithm
    Matrix3f A;
    Vector3f b;
    
    // Build least squares matrices
    for (uint16_t i = 0; i < count; i++) {
        Vector3f s = samples[i];
        
        // Quadratic form: x'Ax + 2b'x + c = 0
        A += s * s.transposed();
        b += s * EXPECTED_FIELD_STRENGTH * EXPECTED_FIELD_STRENGTH;
    }
    
    A /= count;
    b /= count;
    
    // Solve for center point (hard iron offset)
    if (!A.invert()) {
        return false; // Matrix not invertible
    }
    
    result.hard_iron_offset = A * b * 0.5f;
    
    // Calculate soft iron correction matrix
    Matrix3f centered_cov;
    for (uint16_t i = 0; i < count; i++) {
        Vector3f centered = samples[i] - result.hard_iron_offset;
        centered_cov += centered * centered.transposed();
    }
    centered_cov /= (count - 1);
    
    // Eigenvalue decomposition for soft iron matrix
    Vector3f eigenvalues;
    Matrix3f eigenvectors;
    if (!centered_cov.eigen(eigenvalues, eigenvectors)) {
        return false;
    }
    
    // Build soft iron correction matrix
    Vector3f scale_factors;
    scale_factors.x = sqrtf(EXPECTED_FIELD_STRENGTH * EXPECTED_FIELD_STRENGTH / eigenvalues.x);
    scale_factors.y = sqrtf(EXPECTED_FIELD_STRENGTH * EXPECTED_FIELD_STRENGTH / eigenvalues.y);
    scale_factors.z = sqrtf(EXPECTED_FIELD_STRENGTH * EXPECTED_FIELD_STRENGTH / eigenvalues.z);
    
    result.soft_iron_scale = eigenvectors * 
                            Matrix3f(scale_factors.x, 0, 0,
                                   0, scale_factors.y, 0,
                                   0, 0, scale_factors.z) *
                            eigenvectors.transposed();
    
    // Calculate calibration fitness
    result.fitness = calculate_calibration_fitness(samples, count, result);
    result.sample_count = count;
    
    return true;
}
```

#### 3.2.3 Calibration Quality Assessment

```cpp
/**
 * @brief Calculate Magnetometer Calibration Fitness
 * @details Measures how well calibration reduces field magnitude variation
 */
float calculate_calibration_fitness(Vector3f samples[], uint16_t count, const MagCalibration &cal) {
    const float EXPECTED_FIELD = 450.0f; // Expected field strength in μT
    
    float total_error = 0.0f;
    float max_error = 0.0f;
    
    for (uint16_t i = 0; i < count; i++) {
        // Apply calibration correction
        Vector3f corrected = cal.soft_iron_scale * (samples[i] - cal.hard_iron_offset);
        
        // Calculate magnitude error
        float magnitude_error = fabsf(corrected.length() - EXPECTED_FIELD);
        total_error += magnitude_error;
        max_error = MAX(max_error, magnitude_error);
    }
    
    float avg_error = total_error / count;
    float fitness = (1.0f - (avg_error / EXPECTED_FIELD)) * 100.0f;
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Calibration errors - Avg: %.1f μT, Max: %.1f μT", 
                   avg_error, max_error);
    
    return MAX(0.0f, fitness);
}
```

### 3.3 Magnetic Interference Detection and Mitigation

#### 3.3.1 Real-Time Interference Monitoring

```cpp
/**
 * @brief Magnetic Interference Detection System
 * @details Monitors magnetic field consistency during flight
 */
class MagInterferenceDetector {
private:
    float baseline_field_strength;
    float max_deviation_threshold;
    uint32_t interference_start_time;
    bool interference_detected;
    
public:
    bool detect_interference(Vector3f current_field) {
        float current_strength = current_field.length();
        float deviation = fabsf(current_strength - baseline_field_strength);
        
        // Check for significant field strength changes
        if (deviation > max_deviation_threshold) {
            if (!interference_detected) {
                interference_start_time = AP_HAL::millis();
                interference_detected = true;
            }
            
            // Sustained interference detection
            if (AP_HAL::millis() - interference_start_time > 2000) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                              "Magnetic interference: %.0f μT deviation", deviation);
                return true;
            }
        } else {
            interference_detected = false;
        }
        
        return false;
    }
    
    void update_baseline(Vector3f field) {
        baseline_field_strength = field.length();
        max_deviation_threshold = baseline_field_strength * 0.15f; // 15% variation
    }
};
```

#### 3.3.2 Interference Source Identification

| Interference Source | Characteristics | Mitigation Strategy |
|-------------------|-----------------|-------------------|
| **Power Wiring** | Field varies with current draw | Route power cables away from compass |
| **Motors/ESCs** | High-frequency magnetic noise | Use twisted-pair wiring, ferrite cores |
| **Metal Frame** | Permanent field offset | Increase compass mounting distance |
| **Electronic Devices** | RF-induced magnetic fields | EMI shielding, frequency filtering |
| **Battery** | Current-dependent field | Monitor current correlation |

### 3.4 Magnetic Declination Configuration

#### 3.4.1 Automatic Declination Setup

```cpp
/**
 * @brief Automatic Magnetic Declination Configuration
 * @details Calculates local magnetic declination from GPS position
 */
bool setup_magnetic_declination() {
    // Get current GPS position
    Location current_location;
    if (!AP::gps().location(current_location)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS position required for declination setup");
        return false;
    }
    
    // Calculate magnetic declination using World Magnetic Model
    float declination_rad = AP_Declination::get_declination(
        current_location.lat * 1e-7f,
        current_location.lng * 1e-7f);
    
    // Convert to degrees for parameter storage
    float declination_deg = degrees(declination_rad);
    
    // Set compass declination parameter
    compass.set_declination(declination_rad, true); // true = save to EEPROM
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Magnetic declination set: %.2f° at %.6f,%.6f",
                   declination_deg,
                   current_location.lat * 1e-7f,
                   current_location.lng * 1e-7f);
    
    return true;
}
```

## 4. Sensor Alignment and Coordinate Frame Calibration

### 4.1 Flight Controller Board Alignment

#### 4.1.1 Board Orientation Parameter (AHRS_ORIENTATION)

The AHRS_ORIENTATION parameter defines the rotation between the flight controller's internal coordinate system and the vehicle's body frame:

```cpp
/**
 * @brief Flight Controller Orientation Configuration
 * @details AHRS_ORIENTATION parameter values for common mounting orientations
 */
enum class BoardOrientation : uint8_t {
    NONE                = 0,    // Standard mounting (X-forward, Y-right, Z-down)
    YAW_45             = 1,    // Rotated 45° clockwise
    YAW_90             = 2,    // Rotated 90° clockwise  
    YAW_135            = 3,    // Rotated 135° clockwise
    YAW_180            = 4,    // Rotated 180°
    YAW_225            = 5,    // Rotated 225° clockwise
    YAW_270            = 6,    // Rotated 270° clockwise (90° counter-clockwise)
    YAW_315            = 7,    // Rotated 315° clockwise (45° counter-clockwise)
    ROLL_180           = 8,    // Upside down (inverted)
    YAW_45_ROLL_180    = 9,    // 45° yaw + inverted
    YAW_90_ROLL_180    = 10,   // 90° yaw + inverted
    // ... additional orientations up to 102 for custom rotations
    CUSTOM_1           = 101,   // User-defined custom rotation 1
    CUSTOM_2           = 102    // User-defined custom rotation 2
};

/**
 * @brief Determine Board Orientation from Physical Mounting
 * @details Guide for selecting correct AHRS_ORIENTATION value
 */
uint8_t determine_board_orientation() {
    gcs().send_text(MAV_SEVERITY_INFO, "Board orientation determination:");
    gcs().send_text(MAV_SEVERITY_INFO, "1. Identify flight controller arrow/connector direction");
    gcs().send_text(MAV_SEVERITY_INFO, "2. Compare to vehicle nose direction");
    gcs().send_text(MAV_SEVERITY_INFO, "3. Calculate rotation angle (clockwise positive)");
    
    // Common orientations:
    // Arrow points forward (vehicle nose): ORIENTATION = 0
    // Arrow points right: ORIENTATION = 2 (YAW_90)
    // Arrow points backward: ORIENTATION = 4 (YAW_180)  
    // Arrow points left: ORIENTATION = 6 (YAW_270)
    // Upside down, arrow forward: ORIENTATION = 8 (ROLL_180)
    
    return 0; // User must determine based on physical inspection
}
```

#### 4.1.2 Sensor Frame Alignment Validation

```cpp
/**
 * @brief Validate Sensor Frame Alignment
 * @details Verify all sensors report consistent orientation
 */
bool validate_sensor_alignment() {
    const float ALIGNMENT_TOLERANCE = 5.0f; // degrees
    bool alignment_valid = true;
    
    // Get current attitude from each sensor
    Vector3f imu_euler = AP::ahrs().get_euler_angles();
    Vector3f compass_heading = Vector3f(0, 0, compass.calculate_heading(ahrs.get_dcm_matrix()));
    
    // Level vehicle test
    gcs().send_text(MAV_SEVERITY_INFO, "Place vehicle level for alignment test");
    hal.scheduler->delay(5000);
    
    // Collect sensor readings
    Vector3f accel = ins.get_accel(0);
    Vector3f gyro = ins.get_gyro(0);
    Vector3f mag = compass.get_field(0);
    
    // Validate accelerometer Z-axis points down when level
    if (accel.z < 8.0f || accel.z > 11.0f) {  // Expect ~9.81 m/s² down
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Accelerometer Z-axis error: %.2f m/s² (expect ~9.8)", accel.z);
        alignment_valid = false;
    }
    
    // Validate accelerometer X/Y axes near zero when level
    if (fabsf(accel.x) > 1.0f || fabsf(accel.y) > 1.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Accelerometer not level: X=%.2f, Y=%.2f m/s²", accel.x, accel.y);
        alignment_valid = false;
    }
    
    // Rotate vehicle 90° and verify gyroscope response
    gcs().send_text(MAV_SEVERITY_INFO, "Rotate vehicle 90° right around Z-axis");
    hal.scheduler->delay(3000);
    
    Vector3f rotation_gyro = ins.get_gyro(0);
    if (rotation_gyro.z < 0.5f) { // Should read positive for right rotation
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Gyroscope Z-axis direction error: %.2f rad/s", rotation_gyro.z);
        alignment_valid = false;
    }
    
    return alignment_valid;
}
```

### 4.2 Fine Trim Adjustment (AHRS_TRIM_X/Y/Z)

#### 4.2.1 Trim Calibration Theory

Trim parameters compensate for small mounting misalignments between the flight controller and vehicle body frame:

- **AHRS_TRIM_X**: Roll trim compensation (positive = roll right correction)
- **AHRS_TRIM_Y**: Pitch trim compensation (positive = pitch up correction)  
- **AHRS_TRIM_Z**: Yaw trim compensation (not commonly used)

#### 4.2.2 Automated Trim Calibration

```cpp
/**
 * @brief Automated Trim Calibration Procedure
 * @details Calculate optimal trim values for level flight attitude
 */
bool calibrate_ahrs_trim() {
    const uint16_t SAMPLE_COUNT = 400;  // 10 seconds at 40Hz
    const float MAX_TRIM_ANGLE = 0.1745f; // 10 degrees maximum trim
    
    Vector3f accel_sum;
    uint16_t valid_samples = 0;
    
    gcs().send_text(MAV_SEVERITY_INFO, "Begin AHRS trim calibration - hold vehicle level");
    
    // Collect accelerometer samples in level position
    for (uint16_t i = 0; i < SAMPLE_COUNT; i++) {
        Vector3f accel = ins.get_accel(0);
        
        // Validate sample quality (low vibration, near 1G total)
        float total_accel = accel.length();
        if (total_accel > 9.0f && total_accel < 11.0f) {
            accel_sum += accel;
            valid_samples++;
        }
        
        hal.scheduler->delay(25); // 40Hz sampling
        
        // Progress indication
        if (i % 100 == 0) {
            gcs().send_text(MAV_SEVERITY_INFO, "Trim calibration: %u%%", (i * 100) / SAMPLE_COUNT);
        }
    }
    
    if (valid_samples < SAMPLE_COUNT * 0.8f) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Insufficient valid samples: %u/%u", valid_samples, SAMPLE_COUNT);
        return false;
    }
    
    // Calculate average accelerometer reading
    Vector3f accel_avg = accel_sum / valid_samples;
    
    // Calculate required trim angles to make accelerometer read (0,0,-g)
    float trim_roll = atan2f(accel_avg.y, accel_avg.z);
    float trim_pitch = atan2f(-accel_avg.x, accel_avg.z);
    
    // Validate trim angles are reasonable
    if (fabsf(trim_roll) > MAX_TRIM_ANGLE || fabsf(trim_pitch) > MAX_TRIM_ANGLE) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Excessive trim required: Roll=%.1f°, Pitch=%.1f°",
                       degrees(trim_roll), degrees(trim_pitch));
        return false;
    }
    
    // Apply trim correction
    _trim.set_and_save(Vector3f(trim_roll, trim_pitch, 0));
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "AHRS trim calibrated: Roll=%.2f°, Pitch=%.2f°",
                   degrees(trim_roll), degrees(trim_pitch));
    
    return true;
}
```

### 4.3 Multi-IMU Alignment

For vehicles with multiple IMUs, ensure consistent alignment across all sensors:

```cpp
/**
 * @brief Multi-IMU Alignment Verification
 * @details Validate alignment consistency between multiple IMU units
 */
bool validate_multi_imu_alignment() {
    const float MAX_IMU_OFFSET = 2.0f; // Maximum acceptable offset in degrees
    
    uint8_t imu_count = ins.get_accel_count();
    if (imu_count < 2) {
        return true; // Single IMU - no alignment check needed
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Validating %u IMU alignment", imu_count);
    
    // Collect samples from all IMUs
    Vector3f accel_samples[INS_MAX_INSTANCES];
    Vector3f gyro_samples[INS_MAX_INSTANCES];
    
    for (uint8_t i = 0; i < imu_count; i++) {
        Vector3f accel_sum, gyro_sum;
        uint16_t samples = 0;
        
        // Average 100 samples per IMU
        for (uint16_t j = 0; j < 100; j++) {
            accel_sum += ins.get_accel(i);
            gyro_sum += ins.get_gyro(i);
            samples++;
            hal.scheduler->delay(10);
        }
        
        accel_samples[i] = accel_sum / samples;
        gyro_samples[i] = gyro_sum / samples;
    }
    
    // Compare each IMU against primary (IMU 0)
    bool alignment_ok = true;
    for (uint8_t i = 1; i < imu_count; i++) {
        // Calculate attitude difference
        Vector3f accel_diff = accel_samples[i] - accel_samples[0];
        float roll_diff = atan2f(accel_diff.y, accel_diff.z);
        float pitch_diff = atan2f(accel_diff.x, accel_diff.z);
        
        if (degrees(fabsf(roll_diff)) > MAX_IMU_OFFSET || 
            degrees(fabsf(pitch_diff)) > MAX_IMU_OFFSET) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                           "IMU %u misaligned: Roll=%.1f°, Pitch=%.1f°",
                           i, degrees(roll_diff), degrees(pitch_diff));
            alignment_ok = false;
        }
        
        // Check gyroscope alignment
        Vector3f gyro_diff = gyro_samples[i] - gyro_samples[0];
        if (gyro_diff.length() > 0.1f) { // 0.1 rad/s difference threshold
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "IMU %u gyro offset: %.3f rad/s", i, gyro_diff.length());
        }
    }
    
    return alignment_ok;
}
```

## 5. Calibration Validation and Testing

### 5.1 Comprehensive Pre-Arm Validation

The AHRS system includes comprehensive pre-arm checks to validate calibration quality before allowing vehicle operation:

```cpp
/**
 * @brief AHRS Pre-Arm Calibration Validation
 * @details Comprehensive checks before vehicle arming authorization
 */
bool AP_AHRS::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) {
    // Check IMU calibration status
    if (!ins.accel_calibrated_ok_all()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Accelerometer not calibrated");
        return false;
    }
    
    // Check compass calibration
    if (compass.enabled() && !compass.healthy()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Compass not healthy");
        return false;
    }
    
    // Validate attitude estimation convergence
    if (!attitude_converged()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AHRS attitude not converged");
        return false;
    }
    
    // Check EKF health if using EKF backend
    if (active_EKF_type() != EKFType::NONE) {
        nav_filter_status filter_status;
        if (!get_filter_status(filter_status)) {
            hal.util->snprintf(failure_msg, failure_msg_len, "EKF not providing filter status");
            return false;
        }
        
        // Check essential EKF status flags
        if (!filter_status.flags.attitude || 
            !filter_status.flags.horiz_vel || 
            !filter_status.flags.vert_vel) {
            hal.util->snprintf(failure_msg, failure_msg_len, "EKF not healthy");
            return false;
        }
        
        // Check innovation consistency
        if (filter_status.flags.const_pos_mode || 
            filter_status.flags.pred_horiz_pos_rel ||
            filter_status.flags.pred_horiz_pos_abs) {
            hal.util->snprintf(failure_msg, failure_msg_len, "EKF innovation failure");
            return false;
        }
    }
    
    // Check sensor consistency
    if (!check_sensor_consistency()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "Sensor consistency check failed");
        return false;
    }
    
    // Validate trim parameters are reasonable
    Vector3f trim = get_trim();
    if (fabsf(trim.x) > 0.2617f || fabsf(trim.y) > 0.2617f) { // 15 degree limit
        hal.util->snprintf(failure_msg, failure_msg_len, 
                          "Excessive AHRS trim: Roll=%.1f° Pitch=%.1f°",
                          degrees(trim.x), degrees(trim.y));
        return false;
    }
    
    return true;
}
```

### 5.2 In-Flight Calibration Monitoring

#### 5.2.1 Real-Time Health Monitoring

```cpp
/**
 * @brief Real-Time AHRS Health Monitoring
 * @details Continuous monitoring of calibration validity during flight
 */
class AHRSHealthMonitor {
private:
    struct HealthMetrics {
        float attitude_error_rms;      // RMS attitude estimation error
        float position_innovation;     // EKF position innovation magnitude
        float velocity_innovation;     // EKF velocity innovation magnitude
        float mag_field_error;         // Magnetometer field strength error
        float accel_magnitude_error;   // Accelerometer magnitude error
        uint32_t last_update_time;     // Last health update timestamp
    } health_metrics;
    
    bool health_warning_active;
    uint32_t degraded_performance_start;
    
public:
    void update_health_metrics() {
        uint32_t now = AP_HAL::millis();
        
        // Update attitude error estimate
        if (AP::ahrs().active_EKF_type() != AP_AHRS::EKFType::NONE) {
            Vector3f innovation;
            Vector3f innovation_variance;
            
            if (AP::ahrs().get_innovation(innovation) && 
                AP::ahrs().get_innovation_variance(innovation_variance)) {
                health_metrics.position_innovation = innovation.length();
                health_metrics.velocity_innovation = innovation_variance.length();
            }
        }
        
        // Monitor magnetometer field strength
        Vector3f mag_field = AP::compass().get_field(0);
        float expected_field = 450.0f; // Typical Earth field strength
        health_metrics.mag_field_error = fabsf(mag_field.length() - expected_field) / expected_field;
        
        // Monitor accelerometer magnitude
        Vector3f accel = AP::ins().get_accel(0);
        float expected_gravity = 9.80665f;
        health_metrics.accel_magnitude_error = fabsf(accel.length() - expected_gravity) / expected_gravity;
        
        health_metrics.last_update_time = now;
        
        // Check for degraded performance
        check_performance_degradation();
    }
    
private:
    void check_performance_degradation() {
        const float MAX_POSITION_INNOVATION = 5.0f;  // meters
        const float MAX_MAG_ERROR = 0.15f;            // 15% field error
        const float MAX_ACCEL_ERROR = 0.05f;          // 5% gravity error
        
        bool performance_degraded = false;
        
        if (health_metrics.position_innovation > MAX_POSITION_INNOVATION) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "High EKF position innovation: %.1fm", 
                           health_metrics.position_innovation);
            performance_degraded = true;
        }
        
        if (health_metrics.mag_field_error > MAX_MAG_ERROR) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Magnetometer field error: %.1f%%", 
                           health_metrics.mag_field_error * 100.0f);
            performance_degraded = true;
        }
        
        if (health_metrics.accel_magnitude_error > MAX_ACCEL_ERROR) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Accelerometer magnitude error: %.1f%%", 
                           health_metrics.accel_magnitude_error * 100.0f);
            performance_degraded = true;
        }
        
        // Track degraded performance duration
        if (performance_degraded) {
            if (!health_warning_active) {
                degraded_performance_start = AP_HAL::millis();
                health_warning_active = true;
            }
            
            // Trigger recalibration recommendation after sustained degradation
            if (AP_HAL::millis() - degraded_performance_start > 30000) { // 30 seconds
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                               "AHRS performance degraded - recalibration recommended");
            }
        } else {
            health_warning_active = false;
        }
    }
};
```

### 5.3 Calibration Quality Metrics

#### 5.3.1 Quantitative Validation Metrics

```cpp
/**
 * @brief AHRS Calibration Quality Assessment
 * @details Quantitative metrics for calibration validation
 */
struct CalibrationQuality {
    // Accelerometer metrics
    float accel_offset_magnitude;     // Total accelerometer offset magnitude
    float accel_scale_error;          // Scale factor error percentage
    float accel_linearity_error;      // Non-linearity error percentage
    
    // Magnetometer metrics  
    float mag_calibration_fitness;    // Ellipsoid fit quality percentage
    float mag_hard_iron_magnitude;    // Hard iron offset magnitude
    float mag_soft_iron_error;        // Soft iron correction error
    
    // Overall system metrics
    float attitude_accuracy_rms;      // RMS attitude estimation error
    float heading_accuracy_rms;       // RMS heading estimation error
    float position_accuracy_cep;      // Circular Error Probable (50%)
    
    // Health scores (0-100%)
    uint8_t overall_health_score;
    uint8_t imu_health_score;
    uint8_t compass_health_score;
    uint8_t gps_health_score;
};

bool assess_calibration_quality(CalibrationQuality &quality) {
    // Initialize quality structure
    memset(&quality, 0, sizeof(quality));
    
    // Assess accelerometer calibration quality
    Vector3f accel_offsets, accel_scaling;
    if (ins.get_accel_offsets(0, accel_offsets) && 
        ins.get_accel_scaling(0, accel_scaling)) {
        
        quality.accel_offset_magnitude = accel_offsets.length();
        
        // Calculate scale factor error (deviation from 1.0)
        Vector3f scale_error = accel_scaling - Vector3f(1.0f, 1.0f, 1.0f);
        quality.accel_scale_error = scale_error.length() * 100.0f;
        
        // Test accelerometer linearity
        quality.accel_linearity_error = test_accelerometer_linearity();
    }
    
    // Assess magnetometer calibration quality
    Vector3f mag_offsets;
    Matrix3f mag_scaling;
    if (compass.get_offsets(0, mag_offsets) && 
        compass.get_scale_factors(0, mag_scaling)) {
        
        quality.mag_hard_iron_magnitude = mag_offsets.length();
        
        // Calculate soft iron error (deviation from identity matrix)
        Matrix3f identity;
        identity.identity();
        Matrix3f scale_error = mag_scaling - identity;
        quality.mag_soft_iron_error = scale_error.frobeniusNorm() * 100.0f;
        
        // Calculate calibration fitness from recent field measurements
        quality.mag_calibration_fitness = calculate_mag_fitness();
    }
    
    // Assess overall system performance
    if (AP::ahrs().active_EKF_type() != AP_AHRS::EKFType::NONE) {
        // Get EKF accuracy estimates
        float pos_accuracy, vel_accuracy;
        if (AP::ahrs().get_accuracy_estimates(pos_accuracy, vel_accuracy)) {
            quality.position_accuracy_cep = pos_accuracy;
        }
        
        // Estimate attitude accuracy from EKF innovation
        Vector3f attitude_innovation;
        if (AP::ahrs().get_attitude_innovation(attitude_innovation)) {
            quality.attitude_accuracy_rms = attitude_innovation.length() * 57.2958f; // Convert to degrees
        }
    }
    
    // Calculate composite health scores
    quality.imu_health_score = calculate_imu_health_score(quality);
    quality.compass_health_score = calculate_compass_health_score(quality);
    quality.gps_health_score = calculate_gps_health_score(quality);
    
    // Overall health score (weighted average)
    quality.overall_health_score = (quality.imu_health_score * 0.4f +
                                   quality.compass_health_score * 0.3f +
                                   quality.gps_health_score * 0.3f);
    
    // Report quality assessment
    gcs().send_text(MAV_SEVERITY_INFO, "AHRS Calibration Quality Report:");
    gcs().send_text(MAV_SEVERITY_INFO, "Overall: %u%%, IMU: %u%%, Compass: %u%%, GPS: %u%%",
                   quality.overall_health_score,
                   quality.imu_health_score,
                   quality.compass_health_score,
                   quality.gps_health_score);
    
    return (quality.overall_health_score >= 85); // 85% minimum for good calibration
}
```

## 6. Advanced Calibration Procedures

### 6.1 Temperature Compensation Calibration

Temperature variations affect sensor accuracy, particularly for IMUs and magnetometers. Advanced calibration includes temperature compensation:

```cpp
/**
 * @brief Temperature Compensation Calibration
 * @details Calibrate sensor temperature coefficients for improved accuracy
 */
bool calibrate_temperature_compensation() {
    const float MIN_TEMP_RANGE = 20.0f; // Minimum temperature range for calibration
    const uint16_t SAMPLES_PER_TEMP = 100; // Samples per temperature point
    
    struct TempCalPoint {
        float temperature;
        Vector3f accel_reading;
        Vector3f gyro_reading;
        Vector3f mag_reading;
    };
    
    TempCalPoint temp_points[10]; // Up to 10 temperature points
    uint8_t point_count = 0;
    
    gcs().send_text(MAV_SEVERITY_INFO, "Begin temperature compensation calibration");
    gcs().send_text(MAV_SEVERITY_INFO, "Allow system to heat up naturally or use controlled heating");
    
    float start_temp = hal.util->get_temperature();
    float current_temp = start_temp;
    float last_cal_temp = start_temp;
    
    while (point_count < 10 && (current_temp - start_temp) < 40.0f) {
        current_temp = hal.util->get_temperature();
        
        // Take calibration point every 5°C temperature change
        if (fabsf(current_temp - last_cal_temp) >= 5.0f) {
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Recording calibration point at %.1f°C", current_temp);
            
            // Collect sensor samples at this temperature
            Vector3f accel_sum, gyro_sum, mag_sum;
            for (uint16_t i = 0; i < SAMPLES_PER_TEMP; i++) {
                accel_sum += ins.get_accel(0);
                gyro_sum += ins.get_gyro(0);
                mag_sum += compass.get_field(0);
                hal.scheduler->delay(10);
            }
            
            // Store temperature calibration point
            temp_points[point_count].temperature = current_temp;
            temp_points[point_count].accel_reading = accel_sum / SAMPLES_PER_TEMP;
            temp_points[point_count].gyro_reading = gyro_sum / SAMPLES_PER_TEMP;
            temp_points[point_count].mag_reading = mag_sum / SAMPLES_PER_TEMP;
            
            point_count++;
            last_cal_temp = current_temp;
        }
        
        hal.scheduler->delay(1000); // Check temperature every second
    }
    
    if (point_count < 3) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Insufficient temperature range: %.1f°C", 
                       current_temp - start_temp);
        return false;
    }
    
    // Calculate temperature coefficients
    return calculate_temperature_coefficients(temp_points, point_count);
}
```

### 6.2 Dynamic Calibration (In-Flight)

Some calibration parameters can be refined during flight operation:

```cpp
/**
 * @brief Dynamic In-Flight Calibration System
 * @details Continuous calibration refinement during normal operation
 */
class DynamicCalibration {
private:
    struct CalibrationState {
        bool gyro_bias_learning;
        bool mag_declination_learning;
        bool accel_bias_learning;
        uint32_t learning_start_time;
        float confidence_level;
    } state;
    
public:
    void update_dynamic_calibration() {
        // Only perform dynamic calibration in stable flight conditions
        if (!is_stable_flight_condition()) {
            return;
        }
        
        // Update gyroscope bias estimates
        if (state.gyro_bias_learning) {
            update_gyro_bias_estimates();
        }
        
        // Update magnetometer declination
        if (state.mag_declination_learning && AP::gps().status() >= AP_GPS::GPS_OK_FIX_3D) {
            update_magnetic_declination();
        }
        
        // Update accelerometer bias (during level flight)
        if (state.accel_bias_learning && is_level_flight()) {
            update_accel_bias_estimates();
        }
    }
    
private:
    bool is_stable_flight_condition() {
        // Check for stable flight conditions suitable for calibration learning
        Vector3f gyro = ins.get_gyro(0);
        Vector3f accel = ins.get_accel(0);
        
        // Low angular rates (< 10 deg/s)
        if (gyro.length() > 0.175f) {
            return false;
        }
        
        // Near 1G total acceleration (not maneuvering)
        float total_accel = accel.length();
        if (total_accel < 8.5f || total_accel > 11.0f) {
            return false;
        }
        
        // GPS velocity stable (< 2 m/s change)
        Vector2f ground_velocity = AP::ahrs().groundspeed_vector();
        static Vector2f last_velocity;
        float velocity_change = (ground_velocity - last_velocity).length();
        last_velocity = ground_velocity;
        
        if (velocity_change > 2.0f) {
            return false;
        }
        
        return true;
    }
    
    void update_gyro_bias_estimates() {
        // Use EKF gyro bias estimates to improve IMU calibration
        Vector3f ekf_gyro_bias;
        if (AP::ahrs().get_gyro_drift(ekf_gyro_bias)) {
            // Apply learning rate to gradually update bias
            const float LEARNING_RATE = 0.001f;
            Vector3f current_bias = ins.get_gyro_offsets(0);
            Vector3f updated_bias = current_bias + (ekf_gyro_bias - current_bias) * LEARNING_RATE;
            
            // Update gyro bias with learned values
            ins.set_gyro_offsets(0, updated_bias);
        }
    }
    
    void update_magnetic_declination() {
        // Compare GPS course over ground with magnetic heading
        if (AP::gps().ground_speed() > 5.0f) { // Minimum speed for reliable course
            float gps_course = AP::gps().ground_course();
            float mag_heading = AP::compass().calculate_heading(AP::ahrs().get_dcm_matrix());
            
            float declination_error = wrap_PI(gps_course - mag_heading);
            
            // Apply small correction to declination
            const float DECLINATION_LEARNING_RATE = 0.0001f;
            float current_declination = AP::compass().get_declination();
            float updated_declination = current_declination + declination_error * DECLINATION_LEARNING_RATE;
            
            AP::compass().set_declination(updated_declination, false); // Don't save immediately
        }
    }
};
```

## 7. Troubleshooting Calibration Issues

### 7.1 Common Calibration Problems

#### 7.1.1 Accelerometer Calibration Failures

| Problem | Symptoms | Root Cause | Solution |
|---------|----------|------------|----------|
| **Calibration Rejected** | Error during 6-point cal | Excessive vibration | Improve vibration damping, check propeller balance |
| **Poor Accuracy** | Large attitude errors | Temperature sensitivity | Perform temperature compensation calibration |
| **Axis Inversion** | Vehicle flips on arming | Incorrect board orientation | Verify AHRS_ORIENTATION parameter |
| **Scale Factor Error** | Attitude drifts during maneuvers | Manufacturing variation | Use 6-point instead of 1-point calibration |
| **Cross-Coupling** | Attitude errors during acceleration | Sensor mounting stress | Check mechanical mounting, reduce frame flex |

#### 7.1.2 Magnetometer Calibration Failures

| Problem | Symptoms | Root Cause | Solution |
|---------|----------|------------|----------|
| **Poor Fitness** | Calibration <80% fitness | Magnetic interference | Move away from metal objects, power lines |
| **Compass Variance** | High compass variance errors | Soft iron effects | Increase distance from ferrous materials |
| **Heading Jumps** | Sudden heading changes | Hard iron interference | Calibrate away from magnetic sources |
| **GPS/Compass Mismatch** | Course and heading differ | Wrong declination | Set automatic or manual declination |
| **Indoor Calibration** | Cannot achieve good fitness | Building steel structure | Calibrate outdoors away from buildings |

#### 7.1.3 Integration Issues

| Problem | Symptoms | Root Cause | Solution |
|---------|----------|------------|----------|
| **EKF Won't Initialize** | Permanent DCM fallback | Sensor timing issues | Check sensor sample rates, verify wiring |
| **Innovation Failures** | High EKF innovations | Sensor misalignment | Verify sensor mounting, check AHRS_ORIENTATION |
| **Position Jumps** | GPS position discontinuities | GPS/IMU time sync | Check GPS configuration, verify antenna placement |
| **Altitude Drift** | Barometric altitude errors | Temperature/pressure changes | Calibrate barometer, improve thermal insulation |

### 7.2 Diagnostic Tools and Procedures

#### 7.2.1 Sensor Health Diagnostics

```cpp
/**
 * @brief Comprehensive AHRS Diagnostic System
 * @details Automated diagnostic procedures for calibration troubleshooting
 */
class AHRSDiagnostics {
public:
    struct DiagnosticResults {
        // Sensor health status
        bool imu_healthy[INS_MAX_INSTANCES];
        bool compass_healthy[COMPASS_MAX_INSTANCES];
        bool gps_healthy;
        bool barometer_healthy;
        
        // Calibration quality scores
        float accel_cal_quality[INS_MAX_INSTANCES];
        float gyro_cal_quality[INS_MAX_INSTANCES];
        float compass_cal_quality[COMPASS_MAX_INSTANCES];
        
        // Environmental factors
        float vibration_level;
        float temperature_stability;
        float magnetic_interference;
        float gps_multipath_error;
        
        // Overall assessment
        bool calibration_valid;
        char recommendations[500];
    };
    
    bool run_comprehensive_diagnostics(DiagnosticResults &results) {
        gcs().send_text(MAV_SEVERITY_INFO, "Starting AHRS comprehensive diagnostics...");
        
        // Initialize results structure
        memset(&results, 0, sizeof(results));
        strcpy(results.recommendations, "Diagnostic recommendations:\n");
        
        // Test each sensor subsystem
        test_imu_health(results);
        test_compass_health(results);
        test_gps_health(results);
        test_barometer_health(results);
        
        // Assess environmental conditions
        assess_vibration_environment(results);
        assess_thermal_environment(results);
        assess_magnetic_environment(results);
        assess_gps_environment(results);
        
        // Generate overall assessment
        results.calibration_valid = generate_overall_assessment(results);
        
        // Print diagnostic summary
        print_diagnostic_summary(results);
        
        return results.calibration_valid;
    }
    
private:
    void test_imu_health(DiagnosticResults &results) {
        uint8_t imu_count = ins.get_accel_count();
        
        for (uint8_t i = 0; i < imu_count; i++) {
            // Test accelerometer
            Vector3f accel_sample = ins.get_accel(i);
            float accel_magnitude = accel_sample.length();
            
            // Check if accelerometer reading is reasonable (near 1G)
            results.imu_healthy[i] = (accel_magnitude > 8.0f && accel_magnitude < 12.0f);
            
            if (!results.imu_healthy[i]) {
                strcat(results.recommendations, 
                       va("- IMU %u: Accelerometer magnitude error %.2f m/s²\n", 
                          i, accel_magnitude));
            }
            
            // Test gyroscope
            Vector3f gyro_sample = ins.get_gyro(i);
            float gyro_magnitude = gyro_sample.length();
            
            // Check for excessive gyro drift (vehicle should be stationary)
            if (gyro_magnitude > 0.1f) { // 5.7 degrees/second
                strcat(results.recommendations,
                       va("- IMU %u: High gyro drift %.2f rad/s (keep vehicle stationary)\n",
                          i, gyro_magnitude));
                results.imu_healthy[i] = false;
            }
            
            // Calculate calibration quality score
            results.accel_cal_quality[i] = calculate_accel_quality(i);
            results.gyro_cal_quality[i] = calculate_gyro_quality(i);
        }
    }
    
    void test_compass_health(DiagnosticResults &results) {
        uint8_t compass_count = compass.get_count();
        
        for (uint8_t i = 0; i < compass_count; i++) {
            if (!compass.use_for_yaw(i)) {
                continue; // Skip disabled compasses
            }
            
            Vector3f mag_field = compass.get_field(i);
            float field_strength = mag_field.length();
            
            // Check magnetic field strength (typical Earth field: 200-600 μT)
            results.compass_healthy[i] = (field_strength > 100.0f && field_strength < 1000.0f);
            
            if (!results.compass_healthy[i]) {
                strcat(results.recommendations,
                       va("- Compass %u: Abnormal field strength %.0f μT\n",
                          i, field_strength));
            }
            
            // Check for magnetic interference patterns
            float interference_level = detect_magnetic_interference(i);
            if (interference_level > 0.2f) { // 20% field variation
                strcat(results.recommendations,
                       va("- Compass %u: Magnetic interference detected (%.1f%%)\n",
                          i, interference_level * 100.0f));
                results.compass_healthy[i] = false;
            }
            
            results.compass_cal_quality[i] = calculate_compass_quality(i);
        }
    }
    
    void assess_vibration_environment(DiagnosticResults &results) {
        // Collect accelerometer samples to assess vibration
        Vector3f accel_samples[100];
        Vector3f accel_mean;
        
        for (uint8_t i = 0; i < 100; i++) {
            accel_samples[i] = ins.get_accel(0);
            accel_mean += accel_samples[i];
            hal.scheduler->delay(10);
        }
        accel_mean /= 100.0f;
        
        // Calculate vibration level (standard deviation)
        float vibration_sum = 0.0f;
        for (uint8_t i = 0; i < 100; i++) {
            Vector3f deviation = accel_samples[i] - accel_mean;
            vibration_sum += deviation.length_squared();
        }
        
        results.vibration_level = sqrtf(vibration_sum / 99.0f);
        
        // Assess vibration severity
        if (results.vibration_level > 3.0f) { // High vibration threshold
            strcat(results.recommendations,
                   va("- High vibration detected: %.2f m/s² RMS\n"
                      "  Check propeller balance, motor mounts, frame rigidity\n",
                      results.vibration_level));
        } else if (results.vibration_level > 1.0f) {
            strcat(results.recommendations,
                   va("- Moderate vibration: %.2f m/s² RMS - consider vibration damping\n",
                      results.vibration_level));
        }
    }
    
    void print_diagnostic_summary(const DiagnosticResults &results) {
        gcs().send_text(MAV_SEVERITY_INFO, "=== AHRS Diagnostic Summary ===");
        
        // IMU status
        uint8_t healthy_imus = 0;
        for (uint8_t i = 0; i < INS_MAX_INSTANCES; i++) {
            if (results.imu_healthy[i]) healthy_imus++;
        }
        gcs().send_text(MAV_SEVERITY_INFO, "IMUs: %u healthy", healthy_imus);
        
        // Compass status
        uint8_t healthy_compasses = 0;
        for (uint8_t i = 0; i < COMPASS_MAX_INSTANCES; i++) {
            if (results.compass_healthy[i]) healthy_compasses++;
        }
        gcs().send_text(MAV_SEVERITY_INFO, "Compasses: %u healthy", healthy_compasses);
        
        // Environmental assessment
        gcs().send_text(MAV_SEVERITY_INFO, "Vibration: %.2f m/s² RMS", results.vibration_level);
        gcs().send_text(MAV_SEVERITY_INFO, "Magnetic interference: %.1f%%", 
                       results.magnetic_interference * 100.0f);
        
        // Overall result
        if (results.calibration_valid) {
            gcs().send_text(MAV_SEVERITY_INFO, "Overall: CALIBRATION VALID");
        } else {
            gcs().send_text(MAV_SEVERITY_ERROR, "Overall: CALIBRATION REQUIRES ATTENTION");
        }
        
        // Print recommendations
        if (strlen(results.recommendations) > 50) { // Has actual recommendations
            gcs().send_text(MAV_SEVERITY_INFO, "Recommendations:");
            gcs().send_text(MAV_SEVERITY_INFO, "%s", results.recommendations);
        }
    }
};
```

### 7.3 Parameter Recovery and Reset

#### 7.3.1 Calibration Parameter Backup and Restore

```cpp
/**
 * @brief AHRS Parameter Backup and Recovery System
 * @details Save and restore calibration parameters for recovery purposes
 */
class CalibrationBackup {
private:
    struct ParameterBackup {
        // Accelerometer parameters
        Vector3f accel_offsets[INS_MAX_INSTANCES];
        Vector3f accel_scaling[INS_MAX_INSTANCES];
        
        // Gyroscope parameters  
        Vector3f gyro_offsets[INS_MAX_INSTANCES];
        
        // Magnetometer parameters
        Vector3f compass_offsets[COMPASS_MAX_INSTANCES];
        Vector3f compass_scaling[COMPASS_MAX_INSTANCES];
        float compass_declination;
        
        // AHRS parameters
        Vector3f ahrs_trim;
        uint8_t ahrs_orientation;
        float ahrs_gps_gain;
        
        // Metadata
        uint32_t backup_timestamp;
        uint16_t firmware_version;
        char backup_description[64];
    };
    
public:
    bool save_calibration_backup(const char* description) {
        ParameterBackup backup;
        memset(&backup, 0, sizeof(backup));
        
        // Record metadata
        backup.backup_timestamp = AP_HAL::millis();
        backup.firmware_version = 405; // Version 4.5.x
        strncpy(backup.backup_description, description, sizeof(backup.backup_description) - 1);
        
        // Save IMU parameters
        for (uint8_t i = 0; i < ins.get_accel_count(); i++) {
            if (!ins.get_accel_offsets(i, backup.accel_offsets[i]) ||
                !ins.get_accel_scaling(i, backup.accel_scaling[i])) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Failed to read IMU %u parameters", i);
                return false;
            }
            
            backup.gyro_offsets[i] = ins.get_gyro_offsets(i);
        }
        
        // Save compass parameters
        for (uint8_t i = 0; i < compass.get_count(); i++) {
            if (!compass.get_offsets(i, backup.compass_offsets[i])) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Failed to read compass %u offsets", i);
                return false;
            }
            
            // Get scale factors (soft iron correction)
            Matrix3f scale_matrix;
            if (compass.get_scale_factors(i, scale_matrix)) {
                backup.compass_scaling[i] = Vector3f(scale_matrix.a.x, scale_matrix.b.y, scale_matrix.c.z);
            }
        }
        
        backup.compass_declination = compass.get_declination();
        
        // Save AHRS parameters
        backup.ahrs_trim = AP::ahrs().get_trim();
        backup.ahrs_orientation = AP::ahrs().get_orientation();
        backup.ahrs_gps_gain = AP::ahrs().get_gps_gain();
        
        // Write backup to storage
        if (!write_backup_to_storage(backup)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to write calibration backup");
            return false;
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Calibration backup saved: %s", description);
        return true;
    }
    
    bool restore_calibration_backup(uint8_t backup_slot) {
        ParameterBackup backup;
        
        if (!read_backup_from_storage(backup_slot, backup)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to read calibration backup %u", backup_slot);
            return false;
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Restoring calibration: %s", backup.backup_description);
        
        // Restore IMU parameters
        for (uint8_t i = 0; i < ins.get_accel_count(); i++) {
            ins.set_accel_offsets(i, backup.accel_offsets[i]);
            ins.set_accel_scaling(i, backup.accel_scaling[i]);
            ins.set_gyro_offsets(i, backup.gyro_offsets[i]);
        }
        
        // Restore compass parameters
        for (uint8_t i = 0; i < compass.get_count(); i++) {
            compass.set_offsets(i, backup.compass_offsets[i]);
            
            // Restore scale factors
            Matrix3f scale_matrix;
            scale_matrix.identity();
            scale_matrix.a.x = backup.compass_scaling[i].x;
            scale_matrix.b.y = backup.compass_scaling[i].y;
            scale_matrix.c.z = backup.compass_scaling[i].z;
            compass.set_scale_factors(i, scale_matrix);
        }
        
        compass.set_declination(backup.compass_declination, true);
        
        // Restore AHRS parameters
        AP::ahrs().set_trim(backup.ahrs_trim);
        AP::ahrs().set_orientation(backup.ahrs_orientation);
        AP::ahrs().set_gps_gain(backup.ahrs_gps_gain);
        
        gcs().send_text(MAV_SEVERITY_INFO, "Calibration backup restored successfully");
        return true;
    }
    
    void factory_reset_calibration() {
        gcs().send_text(MAV_SEVERITY_WARNING, "Performing factory reset of all calibration parameters");
        
        // Reset IMU calibration to factory defaults
        for (uint8_t i = 0; i < ins.get_accel_count(); i++) {
            ins.set_accel_offsets(i, Vector3f(0, 0, 0));
            ins.set_accel_scaling(i, Vector3f(1, 1, 1));
            ins.set_gyro_offsets(i, Vector3f(0, 0, 0));
        }
        
        // Reset compass calibration
        for (uint8_t i = 0; i < compass.get_count(); i++) {
            compass.set_offsets(i, Vector3f(0, 0, 0));
            Matrix3f identity;
            identity.identity();
            compass.set_scale_factors(i, identity);
        }
        
        // Reset AHRS parameters
        AP::ahrs().set_trim(Vector3f(0, 0, 0));
        AP::ahrs().set_orientation(0); // No rotation
        AP::ahrs().set_gps_gain(1.0f);
        
        gcs().send_text(MAV_SEVERITY_INFO, "Factory reset complete - recalibration required");
    }
};
```

## 8. Automated Calibration and Ground Control Station Integration

### 8.1 Ground Control Station Calibration Interface

Modern ground control stations provide integrated calibration procedures that automate many of the manual steps described in this guide:

#### 8.1.1 Mission Planner Integration

**Accelerometer Calibration**:
1. Navigate to `Initial Setup` → `Mandatory Hardware` → `Accel Calibration`
2. Select calibration type: "6 Point" (recommended) or "1 Point" (basic)
3. Follow on-screen instructions for vehicle positioning
4. Monitor calibration progress and quality indicators
5. Verify successful completion before proceeding

**Compass Calibration**:
1. Navigate to `Initial Setup` → `Mandatory Hardware` → `Compass`
2. Click "Live Calibration" for real-time calibration
3. Rotate vehicle smoothly through all orientations
4. Monitor calibration fitness percentage (target >95%)
5. Complete calibration when fitness stabilizes

**Radio Calibration**:
1. Navigate to `Initial Setup` → `Mandatory Hardware` → `Radio Calibration`
2. Follow transmitter input procedures for all channels
3. Verify control surface movements match transmitter inputs
4. Test failsafe configuration and response

#### 8.1.2 QGroundControl Integration

QGroundControl provides a streamlined calibration workflow:

```
Sensor Calibration Workflow:
1. Vehicle Setup → Sensors
2. Follow guided calibration procedures:
   - Compass (with environmental warning checks)
   - Gyroscope (automatic zero-point calibration)
   - Accelerometer (6-position calibration)
   - Level Horizon (trim adjustment)
3. Automatic validation and quality assessment
4. Parameter backup before and after calibration
```

### 8.2 Automated Calibration Scripts

#### 8.2.1 MAVProxy Automated Calibration

```python
#!/usr/bin/env python3
"""
ArduPilot AHRS Automated Calibration Script
Provides command-line automation for sensor calibration procedures
"""

import time
import math
from pymavlink import mavutil
from argparse import ArgumentParser

class AHRSCalibrator:
    def __init__(self, connection_string):
        """Initialize MAVLink connection and calibration state"""
        self.master = mavutil.mavlink_connection(connection_string)
        self.calibration_state = {
            'accel_done': False,
            'compass_done': False, 
            'gyro_done': False,
            'level_done': False
        }
        
    def wait_heartbeat(self):
        """Wait for initial heartbeat to establish connection"""
        print("Waiting for heartbeat...")
        self.master.wait_heartbeat()
        print(f"Connected to system {self.master.target_system}, component {self.master.target_component}")
        
    def calibrate_accelerometers(self):
        """Automated accelerometer calibration procedure"""
        print("Starting accelerometer calibration...")
        
        # Send accelerometer calibration command
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            0,  # confirmation
            1,  # param1: gyro calibration (0=no, 1=yes)
            1,  # param2: magnetometer calibration (0=no, 1=yes) 
            1,  # param3: ground pressure calibration (0=no, 1=yes)
            0,  # param4: radio RC calibration (0=no, 1=yes)
            1,  # param5: accelerometer calibration (0=no, 1=yes)
            0,  # param6: compass/motor interference calibration (0=no, 1=yes, 2=start, 3=accept, 4=cancel)
            0   # param7: airspeed calibration (0=no, 1=yes)
        )
        
        # Monitor calibration progress
        calibration_positions = [
            "Place vehicle level and click any key",
            "Place vehicle on its LEFT side and click any key", 
            "Place vehicle on its RIGHT side and click any key",
            "Place vehicle nose DOWN and click any key",
            "Place vehicle nose UP and click any key",
            "Place vehicle on its BACK and click any key"
        ]
        
        for i, instruction in enumerate(calibration_positions):
            print(f"Position {i+1}/6: {instruction}")
            input("Press Enter when ready...")
            
            # Send position acknowledgment
            self.master.mav.command_ack_send(
                mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
                mavutil.mavlink.MAV_RESULT_ACCEPTED,
                progress=int((i+1)*100/6),
                result_param2=0,
                target_system=self.master.target_system,
                target_component=self.master.target_component
            )
            
            time.sleep(2)  # Allow data collection
            
        print("Accelerometer calibration complete!")
        self.calibration_state['accel_done'] = True
        
    def calibrate_compass(self):
        """Automated compass calibration procedure"""
        print("Starting compass calibration...")
        print("Rotate vehicle smoothly around all three axes")
        print("Continue until calibration fitness reaches >95%")
        
        # Start compass calibration
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_START_MAG_CAL,
            0,  # confirmation
            0,  # param1: compass mask (0=all)
            1,  # param2: retry (0=no, 1=yes)
            1,  # param3: autosave (0=no, 1=yes)
            0,  # param4: delay (seconds)
            0,  # param5: autoreboot (0=no, 1=yes)
            0,  # param6: reserved
            0   # param7: reserved
        )
        
        # Monitor calibration progress
        start_time = time.time()
        max_calibration_time = 120  # 2 minutes maximum
        
        while time.time() - start_time < max_calibration_time:
            msg = self.master.recv_match(type='MAG_CAL_PROGRESS', blocking=False)
            if msg:
                print(f"Compass {msg.compass_id}: {msg.completion_pct}% complete, "
                      f"fitness: {msg.fitness}%")
                
                if msg.completion_pct >= 100 and msg.fitness >= 95:
                    print(f"Compass {msg.compass_id} calibration successful!")
                    break
                    
            time.sleep(0.5)
            
        # Accept calibration
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_ACCEPT_MAG_CAL,
            0,  # confirmation
            0,  # param1: compass mask (0=all)
            0, 0, 0, 0, 0, 0  # unused parameters
        )
        
        print("Compass calibration complete!")
        self.calibration_state['compass_done'] = True
        
    def level_horizon(self):
        """Automated horizon leveling (trim adjustment)"""
        print("Starting horizon leveling...")
        print("Place vehicle in level flight attitude")
        input("Press Enter when vehicle is level...")
        
        # Send level horizon command
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            0,  # confirmation
            0,  # param1: gyro calibration
            0,  # param2: magnetometer calibration
            0,  # param3: ground pressure calibration
            0,  # param4: radio RC calibration
            0,  # param5: accelerometer calibration
            0,  # param6: compass/motor interference calibration
            1   # param7: level horizon
        )
        
        time.sleep(3)  # Allow processing
        print("Horizon leveling complete!")
        self.calibration_state['level_done'] = True
        
    def validate_calibration(self):
        """Validate all calibration procedures completed successfully"""
        print("\nValidating calibration results...")
        
        # Request parameter list to verify calibration values
        self.master.mav.param_request_list_send(
            self.master.target_system,
            self.master.target_component
        )
        
        # Check critical calibration parameters
        critical_params = [
            'INS_ACCOFFS_X', 'INS_ACCOFFS_Y', 'INS_ACCOFFS_Z',
            'INS_ACCSCAL_X', 'INS_ACCSCAL_Y', 'INS_ACCSCAL_Z',
            'COMPASS_OFS_X', 'COMPASS_OFS_Y', 'COMPASS_OFS_Z',
            'AHRS_TRIM_X', 'AHRS_TRIM_Y'
        ]
        
        param_values = {}
        for param in critical_params:
            value = self.get_parameter(param)
            if value is not None:
                param_values[param] = value
                print(f"{param}: {value:.6f}")
                
        # Validate parameter ranges
        validation_passed = True
        
        # Check accelerometer offsets (should be reasonable)
        for axis in ['X', 'Y', 'Z']:
            offset = param_values.get(f'INS_ACCOFFS_{axis}', 0)
            if abs(offset) > 3.0:  # More than 3 m/s² offset is suspicious
                print(f"WARNING: Large accelerometer {axis} offset: {offset:.3f}")
                validation_passed = False
                
        # Check compass offsets
        compass_offset_magnitude = math.sqrt(
            sum(param_values.get(f'COMPASS_OFS_{axis}', 0)**2 for axis in ['X', 'Y', 'Z'])
        )
        
        if compass_offset_magnitude > 500:  # Large compass offset
            print(f"WARNING: Large compass offset magnitude: {compass_offset_magnitude:.1f}")
            validation_passed = False
            
        # Check trim values
        for axis in ['X', 'Y']:
            trim = param_values.get(f'AHRS_TRIM_{axis}', 0)
            if abs(trim) > 0.17:  # More than 10 degrees trim
                print(f"WARNING: Large AHRS trim {axis}: {math.degrees(trim):.1f}°")
                validation_passed = False
                
        if validation_passed:
            print("\n✓ All calibration parameters within acceptable ranges")
        else:
            print("\n⚠ Some calibration parameters may need attention")
            
        return validation_passed
        
    def get_parameter(self, param_name, timeout=5):
        """Get parameter value from vehicle"""
        self.master.mav.param_request_read_send(
            self.master.target_system,
            self.master.target_component,
            param_name.encode('utf-8'),
            -1
        )
        
        start_time = time.time()
        while time.time() - start_time < timeout:
            msg = self.master.recv_match(type='PARAM_VALUE', blocking=False)
            if msg and msg.param_id.decode('utf-8').rstrip('\x00') == param_name:
                return msg.param_value
            time.sleep(0.1)
            
        return None
        
    def run_full_calibration(self):
        """Execute complete AHRS calibration sequence"""
        print("=== ArduPilot AHRS Automated Calibration ===")
        print("This script will guide you through complete sensor calibration")
        print("Ensure vehicle is powered by battery, not USB, for final steps")
        
        try:
            self.wait_heartbeat()
            
            # Calibration sequence
            self.calibrate_accelerometers()
            self.calibrate_compass()
            self.level_horizon()
            
            # Final validation
            if self.validate_calibration():
                print("\n✓ AHRS calibration completed successfully!")
                print("Vehicle is ready for pre-arm checks and first flight")
            else:
                print("\n⚠ Calibration completed with warnings")
                print("Review parameter values and consider recalibration if needed")
                
        except KeyboardInterrupt:
            print("\nCalibration interrupted by user")
        except Exception as e:
            print(f"\nCalibration failed with error: {e}")

def main():
    parser = ArgumentParser(description='ArduPilot AHRS Automated Calibration')
    parser.add_argument('--connect', default='tcp:127.0.0.1:5760',
                       help='MAVLink connection string')
    args = parser.parse_args()
    
    calibrator = AHRSCalibrator(args.connect)
    calibrator.run_full_calibration()

if __name__ == '__main__':
    main()
```

## 9. Safety Considerations and Best Practices

### 9.1 Safety-Critical Calibration Requirements

**⚠️ MANDATORY SAFETY PROTOCOLS**:

1. **Physical Safety**:
   - Always remove propellers during calibration procedures
   - Secure vehicle on stable, level surface during static calibrations
   - Maintain safe distance from rotating equipment during dynamic tests
   - Use appropriate personal protective equipment (PPE)

2. **Electrical Safety**:
   - Verify stable power supply (battery recommended over USB for critical calibrations)
   - Check all electrical connections before calibration
   - Monitor system temperature during extended calibration procedures
   - Have emergency power disconnect procedures ready

3. **Environmental Safety**:
   - Conduct calibrations away from people, property, and aircraft operations
   - Verify adequate space for compass calibration rotations (minimum 3m radius)
   - Check local regulations for calibration procedures in controlled airspace
   - Monitor weather conditions (avoid rain, high winds, electrical storms)

### 9.2 Calibration Environment Requirements

#### 9.2.1 Optimal Calibration Environment

| Environmental Factor | Requirement | Rationale |
|---------------------|-------------|-----------|
| **Magnetic Environment** | <10% field variation, no metal objects within 10m | Prevents compass calibration contamination |
| **Vibration Level** | <0.5 m/s² RMS ambient vibration | Ensures stable accelerometer readings |
| **Temperature Stability** | ±5°C variation during calibration | Minimizes thermal drift effects |
| **GPS Signal Quality** | Minimum 8 satellites, HDOP <1.5 | Required for GPS-assisted calibrations |
| **Surface Level** | <0.5° deviation from level | Critical for accurate trim and level calibrations |

#### 9.2.2 Calibration Environment Assessment Checklist

```cpp
/**
 * @brief Pre-Calibration Environment Assessment
 * @details Systematic evaluation of calibration environment suitability
 */
bool assess_calibration_environment() {
    bool environment_suitable = true;
    
    // Magnetic environment check
    Vector3f baseline_field = compass.get_field(0);
    float baseline_strength = baseline_field.length();
    
    // Collect field samples over 30 seconds
    float field_variation = 0.0f;
    for (uint8_t i = 0; i < 30; i++) {
        hal.scheduler->delay(1000);
        Vector3f current_field = compass.get_field(0);
        float current_strength = current_field.length();
        float variation = fabsf(current_strength - baseline_strength) / baseline_strength;
        field_variation = MAX(field_variation, variation);
    }
    
    if (field_variation > 0.1f) { // 10% variation threshold
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "High magnetic field variation: %.1f%% - find different location",
                       field_variation * 100.0f);
        environment_suitable = false;
    }
    
    // Vibration assessment
    Vector3f accel_sum;
    float vibration_level = 0.0f;
    for (uint16_t i = 0; i < 100; i++) {
        Vector3f accel = ins.get_accel(0);
        accel_sum += accel;
        hal.scheduler->delay(10);
    }
    Vector3f accel_mean = accel_sum / 100.0f;
    
    // Calculate vibration RMS
    float vibration_sum = 0.0f;
    for (uint16_t i = 0; i < 100; i++) {
        Vector3f accel = ins.get_accel(0);
        Vector3f deviation = accel - accel_mean;
        vibration_sum += deviation.length_squared();
        hal.scheduler->delay(10);
    }
    vibration_level = sqrtf(vibration_sum / 99.0f);
    
    if (vibration_level > 0.5f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "High ambient vibration: %.2f m/s² - find more stable location",
                       vibration_level);
        environment_suitable = false;
    }
    
    // GPS signal quality check (if GPS calibration needed)
    if (AP::gps().status() >= AP_GPS::GPS_OK_FIX_3D) {
        uint8_t num_sats = AP::gps().num_sats();
        float hdop = AP::gps().get_hdop() * 0.01f; // Convert to meters
        
        if (num_sats < 8) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Insufficient GPS satellites: %u (need 8+)", num_sats);
            // GPS quality affects some calibrations but isn't always required
        }
        
        if (hdop > 1.5f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Poor GPS accuracy: HDOP %.1fm", hdop);
        }
    }
    
    // Temperature stability assessment
    float temperature_start = hal.util->get_temperature();
    hal.scheduler->delay(60000); // Wait 1 minute
    float temperature_end = hal.util->get_temperature();
    float temperature_change = fabsf(temperature_end - temperature_start);
    
    if (temperature_change > 5.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "High temperature variation: %.1f°C in 1 minute",
                       temperature_change);
        // Continue but recommend monitoring
    }
    
    if (environment_suitable) {
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Calibration environment assessment: PASSED");
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Magnetic variation: %.1f%%, Vibration: %.2f m/s²",
                       field_variation * 100.0f, vibration_level);
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Calibration environment assessment: FAILED");
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Address environmental issues before calibration");
    }
    
    return environment_suitable;
}
```

### 9.3 Post-Calibration Safety Validation

#### 9.3.1 Comprehensive Safety Check Sequence

After completing calibration, perform mandatory safety validation:

```cpp
/**
 * @brief Post-Calibration Safety Validation
 * @details Comprehensive safety checks after calibration completion
 */
bool perform_post_calibration_safety_check() {
    gcs().send_text(MAV_SEVERITY_INFO, "Beginning post-calibration safety validation...");
    
    bool safety_check_passed = true;
    
    // 1. Attitude Response Test
    gcs().send_text(MAV_SEVERITY_INFO, "Testing attitude response...");
    if (!test_attitude_response()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "FAIL: Attitude response test");
        safety_check_passed = false;
    }
    
    // 2. Compass-GPS Heading Comparison
    gcs().send_text(MAV_SEVERITY_INFO, "Validating compass-GPS heading alignment...");
    if (!test_compass_gps_alignment()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "FAIL: Compass-GPS alignment test");
        safety_check_passed = false;
    }
    
    // 3. Accelerometer Magnitude Test
    gcs().send_text(MAV_SEVERITY_INFO, "Validating accelerometer calibration...");
    if (!test_accelerometer_magnitude()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "FAIL: Accelerometer magnitude test");
        safety_check_passed = false;
    }
    
    // 4. EKF Initialization Test
    gcs().send_text(MAV_SEVERITY_INFO, "Testing EKF initialization...");
    if (!test_ekf_initialization()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "FAIL: EKF initialization test");
        safety_check_passed = false;
    }
    
    // 5. Control Surface Response Test (if applicable)
    if (is_control_surface_vehicle()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Testing control surface response...");
        if (!test_control_surface_response()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "FAIL: Control surface response test");
            safety_check_passed = false;
        }
    }
    
    // 6. Failsafe System Test
    gcs().send_text(MAV_SEVERITY_INFO, "Testing failsafe systems...");
    if (!test_failsafe_systems()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "FAIL: Failsafe system test");
        safety_check_passed = false;
    }
    
    // Final assessment
    if (safety_check_passed) {
        gcs().send_text(MAV_SEVERITY_INFO, "✓ POST-CALIBRATION SAFETY CHECK: PASSED");
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle cleared for pre-arm checks and flight");
    } else {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "✗ POST-CALIBRATION SAFETY CHECK: FAILED");
        gcs().send_text(MAV_SEVERITY_CRITICAL, "DO NOT ATTEMPT FLIGHT - Address failures first");
    }
    
    return safety_check_passed;
}

bool test_attitude_response() {
    const float RESPONSE_THRESHOLD = 2.0f; // degrees
    bool test_passed = true;
    
    // Record initial attitude
    Vector3f initial_attitude = AP::ahrs().get_euler_angles();
    
    // Test roll response
    gcs().send_text(MAV_SEVERITY_INFO, "Tilt vehicle 30° right and return to level");
    input("Press Enter when ready...");
    
    Vector3f max_attitude = initial_attitude;
    uint32_t test_start = AP_HAL::millis();
    
    // Monitor attitude change for 10 seconds
    while (AP_HAL::millis() - test_start < 10000) {
        Vector3f current_attitude = AP::ahrs().get_euler_angles();
        
        if (fabsf(current_attitude.x) > fabsf(max_attitude.x)) {
            max_attitude.x = current_attitude.x;
        }
        
        hal.scheduler->delay(50);
    }
    
    float max_roll_degrees = degrees(max_attitude.x);
    if (max_roll_degrees < 20.0f) { // Should have seen at least 20° roll
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Insufficient roll response: %.1f° (expected >20°)", 
                       max_roll_degrees);
        test_passed = false;
    }
    
    // Check return to level
    Vector3f final_attitude = AP::ahrs().get_euler_angles();
    float final_roll_error = degrees(fabsf(final_attitude.x - initial_attitude.x));
    
    if (final_roll_error > RESPONSE_THRESHOLD) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Roll not returned to level: %.1f° error", 
                       final_roll_error);
        test_passed = false;
    }
    
    return test_passed;
}

bool test_compass_gps_alignment() {
    // Requires GPS fix and movement for heading comparison
    if (AP::gps().status() < AP_GPS::GPS_OK_FIX_3D) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS fix required for compass-GPS test - skipping");
        return true; // Don't fail if GPS unavailable
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Move vehicle forward 10m in straight line");
    input("Press Enter when ready to start...");
    
    // Record initial position and heading
    Location start_pos;
    if (!AP::gps().location(start_pos)) {
        return false;
    }
    
    float compass_heading = AP::compass().calculate_heading(AP::ahrs().get_dcm_matrix());
    
    gcs().send_text(MAV_SEVERITY_INFO, "Move forward now...");
    input("Press Enter when movement complete...");
    
    // Get final position
    Location end_pos;
    if (!AP::gps().location(end_pos)) {
        return false;
    }
    
    // Calculate GPS course
    float gps_bearing = start_pos.get_bearing_to(end_pos) * 0.01f; // Convert to radians
    float distance = start_pos.get_distance(end_pos);
    
    if (distance < 8.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Insufficient movement: %.1fm (need >8m)", distance);
        return false;
    }
    
    // Compare compass heading with GPS course
    float heading_error = degrees(wrap_PI(compass_heading - gps_bearing));
    
    if (fabsf(heading_error) > 15.0f) { // 15° tolerance
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Compass-GPS heading error: %.1f° (compass: %.1f°, GPS: %.1f°)",
                       heading_error, degrees(compass_heading), degrees(gps_bearing));
        return false;
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Compass-GPS alignment good: %.1f° error", fabsf(heading_error));
    return true;
}
```

## 10. Calibration Maintenance and Periodic Validation

### 10.1 Calibration Longevity and Drift

Sensor calibrations degrade over time due to various factors. Understanding calibration longevity helps establish appropriate maintenance schedules:

#### 10.1.1 Calibration Drift Factors

| Sensor Type | Primary Drift Causes | Typical Drift Rate | Recalibration Interval |
|-------------|---------------------|-------------------|----------------------|
| **Gyroscope** | Temperature cycling, aging | 0.1-1°/hour over 6 months | 6-12 months |
| **Accelerometer** | Mechanical stress, temperature | 0.01-0.1 m/s² over 12 months | 12-24 months |
| **Magnetometer** | Hard iron changes, soft iron shifts | 1-5° heading error over 12 months | 6-12 months or after modifications |
| **Barometer** | Altitude changes, sensor aging | 1-5m offset over 6 months | 6-12 months |

#### 10.1.2 Predictive Calibration Monitoring

```cpp
/**
 * @brief Predictive Calibration Monitoring System
 * @details Tracks calibration quality over time and predicts maintenance needs
 */
class CalibrationMonitoring {
private:
    struct CalibrationHistory {
        uint32_t calibration_timestamp;
        float initial_quality_score;
        float current_quality_score;
        uint32_t flight_hours;
        uint16_t power_cycles;
        float temperature_extremes[2]; // min, max temperatures seen
        bool requires_attention;
    };
    
    CalibrationHistory history[4]; // IMU, Compass, Baro, GPS
    
public:
    void update_calibration_monitoring() {
        uint32_t now = AP_HAL::millis();
        
        // Update IMU calibration quality
        history[0].current_quality_score = assess_imu_calibration_quality();
        
        // Update compass calibration quality
        history[1].current_quality_score = assess_compass_calibration_quality();
        
        // Update barometer calibration quality
        history[2].current_quality_score = assess_baro_calibration_quality();
        
        // Check for degradation
        for (uint8_t i = 0; i < 4; i++) {
            float quality_degradation = history[i].initial_quality_score - history[i].current_quality_score;
            
            if (quality_degradation > 20.0f) { // 20% degradation
                gcs().send_text(MAV_SEVERITY_WARNING, 
                               "Sensor %u calibration degraded by %.1f%% - maintenance recommended",
                               i, quality_degradation);
                history[i].requires_attention = true;
            }
        }
        
        // Predict maintenance requirements
        predict_calibration_maintenance();
    }
    
private:
    void predict_calibration_maintenance() {
        uint32_t flight_hours = get_total_flight_hours();
        uint16_t power_cycles = get_power_cycle_count();
        
        // IMU maintenance prediction
        if (flight_hours > 500 || power_cycles > 1000) {
            if (!history[0].requires_attention) {
                gcs().send_text(MAV_SEVERITY_INFO, 
                               "IMU calibration check recommended (flight hours: %u, cycles: %u)",
                               flight_hours, power_cycles);
            }
        }
        
        // Compass maintenance prediction (more sensitive to modifications)
        static uint32_t last_modification_check = 0;
        if (AP_HAL::millis() - last_modification_check > 86400000) { // Daily check
            if (detect_vehicle_modifications()) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                               "Vehicle modifications detected - compass recalibration recommended");
                history[1].requires_attention = true;
            }
            last_modification_check = AP_HAL::millis();
        }
    }
    
    bool detect_vehicle_modifications() {
        // Check for significant changes in magnetic field patterns
        static Vector3f baseline_field;
        static bool baseline_set = false;
        
        Vector3f current_field = compass.get_field(0);
        
        if (!baseline_set) {
            baseline_field = current_field;
            baseline_set = true;
            return false;
        }
        
        float field_change = (current_field - baseline_field).length();
        return (field_change > 50.0f); // 50 μT change indicates modification
    }
    
    float assess_compass_calibration_quality() {
        // Assess compass calibration by measuring field magnitude consistency
        Vector3f field_samples[50];
        float field_strengths[50];
        
        for (uint8_t i = 0; i < 50; i++) {
            field_samples[i] = compass.get_field(0);
            field_strengths[i] = field_samples[i].length();
            hal.scheduler->delay(100);
        }
        
        // Calculate field strength variation
        float mean_strength = 0.0f;
        for (uint8_t i = 0; i < 50; i++) {
            mean_strength += field_strengths[i];
        }
        mean_strength /= 50.0f;
        
        float variance = 0.0f;
        for (uint8_t i = 0; i < 50; i++) {
            float deviation = field_strengths[i] - mean_strength;
            variance += deviation * deviation;
        }
        variance /= 49.0f;
        
        float std_deviation = sqrtf(variance);
        float consistency = (1.0f - (std_deviation / mean_strength)) * 100.0f;
        
        return MAX(0.0f, consistency);
    }
};
```

### 10.2 Seasonal and Environmental Calibration Updates

#### 10.2.1 Environmental Adaptation Requirements

Different operating environments may require calibration adjustments:

```cpp
/**
 * @brief Environmental Calibration Adaptation
 * @details Adjust calibrations for different operating environments
 */
bool adapt_calibration_for_environment(EnvironmentType env_type) {
    switch (env_type) {
        case ENVIRONMENT_ARCTIC:
            // Extreme cold operations (-40°C to -10°C)
            return adapt_for_cold_weather();
            break;
            
        case ENVIRONMENT_DESERT:
            // High temperature operations (40°C to 60°C)
            return adapt_for_hot_weather();
            break;
            
        case ENVIRONMENT_HIGH_ALTITUDE:
            // Operations above 3000m altitude
            return adapt_for_altitude();
            break;
            
        case ENVIRONMENT_MARINE:
            // Maritime operations with salt spray
            return adapt_for_marine_conditions();
            break;
            
        case ENVIRONMENT_URBAN:
            // Urban operations with magnetic interference
            return adapt_for_urban_environment();
            break;
            
        default:
            return true; // Standard environment, no adaptation needed
    }
}

bool adapt_for_cold_weather() {
    gcs().send_text(MAV_SEVERITY_INFO, "Adapting calibration for cold weather operations");
    
    // Adjust temperature compensation coefficients
    float temp_coeff_adjustment = 1.5f; // Increase temperature sensitivity
    
    // Update IMU temperature compensation
    for (uint8_t i = 0; i < ins.get_accel_count(); i++) {
        Vector3f temp_coeffs = ins.get_temperature_coefficients(i);
        temp_coeffs *= temp_coeff_adjustment;
        ins.set_temperature_coefficients(i, temp_coeffs);
    }
    
    // Increase compass calibration frequency monitoring
    compass.set_calibration_check_interval(3600); // Check every hour instead of daily
    
    // Adjust barometer for cold weather density changes
    float cold_weather_offset = calculate_cold_weather_baro_offset();
    baro.set_altitude_offset(cold_weather_offset);
    
    gcs().send_text(MAV_SEVERITY_INFO, "Cold weather calibration adaptation complete");
    return true;
}

bool adapt_for_urban_environment() {
    gcs().send_text(MAV_SEVERITY_INFO, "Adapting calibration for urban magnetic environment");
    
    // Increase compass innovation thresholds to handle interference
    float urban_compass_tolerance = 1.5f; // 50% more tolerance
    
    // Enable enhanced magnetic interference detection
    compass.set_interference_detection(true);
    compass.set_interference_threshold(200.0f); // 200 μT threshold
    
    // Increase GPS/compass fusion weighting toward GPS
    AP::ahrs().set_gps_gain(1.2f); // Increase GPS influence
    
    // Enable automatic compass switching if multiple compasses available
    if (compass.get_count() > 1) {
        compass.set_auto_switch(true);
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Urban environment calibration adaptation complete");
    return true;
}
```

### 10.3 Calibration Record Keeping and Traceability

#### 10.3.1 Comprehensive Calibration Logging

```cpp
/**
 * @brief Calibration Record Management System
 * @details Maintain detailed records of all calibration activities
 */
class CalibrationRecordKeeper {
private:
    struct CalibrationRecord {
        uint32_t timestamp;
        uint8_t calibration_type; // IMU, Compass, Baro, etc.
        uint8_t sensor_index;
        float pre_calibration_quality;
        float post_calibration_quality;
        char calibration_method[32]; // "6-point", "magnetic-field", etc.
        char operator_id[16];
        char location_description[64];
        float environmental_conditions[4]; // temp, humidity, pressure, mag field
        bool calibration_successful;
        char notes[128];
    };
    
    static const uint16_t MAX_RECORDS = 100;
    CalibrationRecord records[MAX_RECORDS];
    uint16_t record_count;
    uint16_t next_record_index;
    
public:
    bool log_calibration_event(uint8_t cal_type, uint8_t sensor_idx, 
                              const char* method, const char* operator_name,
                              bool success, const char* notes = nullptr) {
        
        if (record_count >= MAX_RECORDS) {
            // Circular buffer - overwrite oldest record
            next_record_index = (next_record_index + 1) % MAX_RECORDS;
        } else {
            record_count++;
        }
        
        CalibrationRecord& record = records[next_record_index];
        
        // Fill record information
        record.timestamp = AP_HAL::millis();
        record.calibration_type = cal_type;
        record.sensor_index = sensor_idx;
        strncpy(record.calibration_method, method, sizeof(record.calibration_method) - 1);
        strncpy(record.operator_id, operator_name, sizeof(record.operator_id) - 1);
        record.calibration_successful = success;
        
        // Environmental conditions
        record.environmental_conditions[0] = hal.util->get_temperature();
        record.environmental_conditions[1] = get_humidity(); // If available  
        record.environmental_conditions[2] = baro.get_pressure();
        record.environmental_conditions[3] = compass.get_field(0).length();
        
        // Location information
        Location current_loc;
        if (AP::gps().location(current_loc)) {
            snprintf(record.location_description, sizeof(record.location_description),
                    "GPS: %.6f,%.6f Alt: %.0fm",
                    current_loc.lat * 1e-7f, current_loc.lng * 1e-7f, 
                    current_loc.alt * 0.01f);
        } else {
            strcpy(record.location_description, "GPS unavailable");
        }
        
        // Notes
        if (notes) {
            strncpy(record.notes, notes, sizeof(record.notes) - 1);
        } else {
            strcpy(record.notes, "");
        }
        
        // Advance index for next record
        next_record_index = (next_record_index + 1) % MAX_RECORDS;
        
        // Save records to persistent storage
        save_records_to_storage();
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Calibration record logged: %s %s sensor %u",
                       method, success ? "SUCCESS" : "FAILED", sensor_idx);
        
        return true;
    }
    
    void generate_calibration_report() {
        gcs().send_text(MAV_SEVERITY_INFO, "=== CALIBRATION HISTORY REPORT ===");
        gcs().send_text(MAV_SEVERITY_INFO, "Total calibration events: %u", record_count);
        
        // Count successful vs failed calibrations
        uint16_t successful = 0, failed = 0;
        uint32_t most_recent_timestamp = 0;
        
        for (uint16_t i = 0; i < record_count; i++) {
            if (records[i].calibration_successful) {
                successful++;
            } else {
                failed++;
            }
            
            if (records[i].timestamp > most_recent_timestamp) {
                most_recent_timestamp = records[i].timestamp;
            }
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Success rate: %u/%u (%.1f%%)", 
                       successful, record_count, 
                       (float)successful * 100.0f / record_count);
        
        // Time since last calibration
        uint32_t time_since_last = AP_HAL::millis() - most_recent_timestamp;
        uint32_t days_since_last = time_since_last / 86400000; // Convert to days
        
        gcs().send_text(MAV_SEVERITY_INFO, "Last calibration: %u days ago", days_since_last);
        
        // Recent calibration events (last 10)
        gcs().send_text(MAV_SEVERITY_INFO, "Recent calibration events:");
        uint16_t start_idx = (record_count > 10) ? record_count - 10 : 0;
        
        for (uint16_t i = start_idx; i < record_count; i++) {
            CalibrationRecord& rec = records[i];
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "%u days ago: %s sensor %u (%s) - %s",
                           (AP_HAL::millis() - rec.timestamp) / 86400000,
                           get_calibration_type_name(rec.calibration_type),
                           rec.sensor_index,
                           rec.calibration_method,
                           rec.calibration_successful ? "SUCCESS" : "FAILED");
        }
    }
    
private:
    const char* get_calibration_type_name(uint8_t cal_type) {
        switch (cal_type) {
            case 0: return "IMU";
            case 1: return "Compass";
            case 2: return "Barometer";
            case 3: return "GPS";
            case 4: return "Airspeed";
            default: return "Unknown";
        }
    }
    
    bool save_records_to_storage() {
        // Save calibration records to SD card or flash storage
        // Implementation depends on available storage backend
        return true;
    }
};
```

## Conclusion

This comprehensive AHRS calibration guide provides the essential procedures and best practices for ensuring optimal performance of the ArduPilot attitude and heading reference system. Proper calibration is fundamental to safe and reliable autonomous vehicle operation.

### Key Takeaways

1. **Safety First**: Always follow safety protocols and perform calibrations in appropriate environments away from people and property.

2. **Systematic Approach**: Follow the prescribed calibration sequence: accelerometer → magnetometer → sensor alignment → validation.

3. **Quality Validation**: Use quantitative metrics to validate calibration quality and ensure all parameters are within acceptable ranges.

4. **Environmental Awareness**: Understand how environmental conditions affect calibration quality and adapt procedures accordingly.

5. **Maintenance Schedule**: Establish regular calibration maintenance based on flight hours, environmental conditions, and vehicle modifications.

6. **Record Keeping**: Maintain detailed calibration records for traceability and troubleshooting purposes.

### Support and Resources

For additional support with AHRS calibration procedures:

- **ArduPilot Documentation**: [ardupilot.org/copter/docs/common-imu-calibration.html](https://ardupilot.org/copter/docs/common-imu-calibration.html)
- **ArduPilot Forum**: [discuss.ardupilot.org](https://discuss.ardupilot.org) - Community support and troubleshooting
- **Ground Control Station Guides**: Specific calibration procedures for Mission Planner, QGroundControl, and other GCS applications
- **AHRS Integration Examples**: `/libraries/AP_AHRS/docs/integration_examples.md`
- **AHRS Testing Guide**: `/libraries/AP_AHRS/docs/testing_guide.md`

### Safety Reminder

**⚠️ CRITICAL**: The AHRS system directly affects vehicle safety. Improper calibration can result in loss of control, crashes, property damage, or injury. When in doubt, seek assistance from experienced ArduPilot users or consider professional calibration services for safety-critical applications.

Always perform thorough ground testing and validation before first flight after calibration changes.

---

*Source: ArduPilot Development Team*  
*Document Version: 1.0*  
*Last Updated: December 2024*  
*Target ArduPilot Version: 4.5+*