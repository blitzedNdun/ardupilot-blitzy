# AP_NavEKF3 - Extended Kalman Filter Version 3

## Overview

The AP_NavEKF3 library implements ArduPilot's third-generation Extended Kalman Filter (EKF3) for autonomous vehicle navigation and state estimation. This advanced 24-state filter provides comprehensive sensor fusion capabilities, multi-core redundancy, and robust failsafe mechanisms essential for safety-critical autonomous operations across aircraft, ground vehicles, marine vessels, and submarines.

EKF3 represents a significant advancement over the legacy EKF2 implementation, offering improved algorithm performance, enhanced sensor fault tolerance, better GPS-denied navigation capabilities, and expanded sensor integration options including visual odometry, external navigation systems, and advanced aerodynamic modeling.

### Key Capabilities

- **24-State Estimation**: Position, velocity, attitude, sensor biases, wind velocity, and magnetic field parameters
- **Multi-Core Architecture**: Up to 3 independent filter cores with automatic lane switching for enhanced reliability
- **Comprehensive Sensor Fusion**: GPS, IMU, compass, barometer, optical flow, rangefinder, beacon systems, and external navigation
- **Advanced Features**: Drag coefficient estimation, visual-inertial navigation, wheel odometry, and external positioning systems
- **Real-Time Diagnostics**: Continuous health monitoring, innovation analysis, and performance metrics
- **Safety-Critical Design**: Robust failsafe mechanisms, pre-arm validation, and graceful degradation modes

### Vehicle Type Support

EKF3 supports all ArduPilot vehicle types with optimized configurations:

| Vehicle Type | Primary Benefits | Specialized Features |
|--------------|-----------------|---------------------|
| **ArduCopter** | GPS-denied hover, precision landing | Optical flow fusion, visual odometry |
| **ArduPlane** | Wind estimation, airspeed validation | Drag fusion, aerodynamic modeling |
| **ArduRover** | Wheel slip compensation, GPS backup | Wheel odometry, body-frame navigation |
| **ArduSub** | Underwater navigation, current estimation | Pressure-based altitude, DVL integration |
| **AntennaTracker** | Precise target following | Enhanced heading estimation |

## Architecture Overview

### 24-State Filter Architecture

EKF3 estimates a comprehensive 24-dimensional state vector providing complete vehicle navigation information:

```mermaid
graph TB
    subgraph "EKF3 State Vector (24 States)"
        subgraph "Navigation States"
            A1[Position NED<br/>3 States]
            A2[Velocity NED<br/>3 States] 
            A3[Attitude Quaternion<br/>4 States]
        end
        
        subgraph "Sensor Bias States"
            B1[Gyro Bias XYZ<br/>3 States]
            B2[Accel Bias XYZ<br/>3 States]
        end
        
        subgraph "Environment States"
            C1[Wind Velocity NE<br/>2 States]
            C2[Magnetic Field Earth NED<br/>3 States]
            C3[Magnetic Field Body XYZ<br/>3 States]
        end
    end
    
    A1 --> D[Navigation Output]
    A2 --> D
    A3 --> D
    B1 --> E[Sensor Calibration]
    B2 --> E
    C1 --> F[Environmental Modeling]
    C2 --> F
    C3 --> F
    
    D --> G[Flight Control System]
    E --> H[Sensor Validation]
    F --> I[Mission Planning]
```

### Multi-Core Filter Management

EKF3 operates multiple independent filter cores for enhanced reliability and fault tolerance:

```mermaid
graph LR
    subgraph "Multi-Core EKF3 Architecture"
        subgraph "Core Management"
            A[Core Selection Logic]
            B[Health Monitoring]
            C[Lane Switching]
        end
        
        subgraph "Filter Cores"
            D[Core 0 - Primary]
            E[Core 1 - Secondary] 
            F[Core 2 - Tertiary]
        end
        
        subgraph "Sensor Inputs"
            G[IMU Data]
            H[GPS Data]
            I[Compass Data]
            J[Barometer Data]
            K[Auxiliary Sensors]
        end
        
        subgraph "Outputs"
            L[Primary Estimates]
            M[Backup Estimates]
            N[Diagnostic Data]
        end
    end
    
    G --> D
    G --> E
    G --> F
    H --> D
    H --> E
    H --> F
    I --> D
    I --> E
    I --> F
    J --> D
    J --> E
    J --> F
    K --> D
    K --> E
    K --> F
    
    A --> B
    B --> C
    
    D --> A
    E --> A
    F --> A
    
    D --> L
    E --> M
    F --> N
```

## Sensor Fusion Capabilities

### Core Sensor Integration

EKF3 integrates data from multiple sensor categories with adaptive noise modeling and fault detection:

| Sensor Category | Supported Types | Fusion Frequency | Key Benefits |
|----------------|----------------|------------------|--------------|
| **Inertial** | IMU (Gyro/Accel) | 400-8000Hz | Attitude, angular rates, specific force |
| **GNSS** | GPS, GLONASS, BeiDou, Galileo | 5-25Hz | Absolute positioning, velocity, time |
| **Magnetic** | Internal/External compass | 75Hz | Heading reference, interference detection |
| **Pressure** | Barometer, airspeed | 50Hz | Altitude, vertical velocity, airspeed |
| **Visual** | Optical flow, cameras | 20-50Hz | GPS-denied navigation, precision landing |
| **Ranging** | LiDAR, ultrasonic, radar | 20-100Hz | Height above ground, obstacle detection |
| **External** | RTK, motion capture, SLAM | 10-100Hz | Precision positioning, indoor navigation |

### Advanced Sensor Fusion Features

#### Multi-GPS Support and Blending

EKF3 supports up to 3 GPS receivers with intelligent blending and automatic failover:

- **GPS Health Monitoring**: Continuous validation of fix quality, satellite count, and geometric dilution
- **Automatic Failover**: Seamless switching between GPS receivers during failures or degraded performance
- **RTK Integration**: Centimeter-level precision positioning with Real-Time Kinematic corrections
- **Anti-Spoofing**: Cross-validation between multiple receivers to detect GPS spoofing attempts

#### Visual-Inertial Navigation

Advanced visual odometry integration for GPS-denied environments:

```mermaid
graph TB
    subgraph "Visual-Inertial Navigation Pipeline"
        A[Camera Input] --> B[Optical Flow Processing]
        B --> C[Feature Tracking]
        C --> D[Body-Frame Velocity]
        
        E[IMU Data] --> F[Attitude Estimation]
        F --> G[Motion Compensation]
        
        D --> H[EKF3 Fusion]
        G --> H
        
        H --> I[Position Hold]
        H --> J[Precision Landing]
        H --> K[Indoor Navigation]
    end
```

#### External Navigation Integration

Support for high-precision external positioning systems:

- **Motion Capture Systems**: OptiTrack, Vicon integration for centimeter-level indoor positioning
- **SLAM Systems**: Real-time localization and mapping from companion computers
- **RTK Base Stations**: Network RTK and custom base station configurations
- **Custom Protocols**: Flexible integration via MAVLink VISION_POSITION_ESTIMATE messages

### Sensor Selection and Management

EKF3 implements intelligent sensor selection with multiple redundancy levels:

```mermaid
graph TB
    subgraph "Sensor Source Management"
        A[Primary Source Set] --> D[Active Sensors]
        B[Secondary Source Set] --> D
        C[Tertiary Source Set] --> D
        
        D --> E[Health Monitoring]
        E --> F{Sensor Health OK?}
        
        F -->|Yes| G[Continue Current]
        F -->|No| H[Evaluate Alternatives]
        
        H --> I{Backup Available?}
        I -->|Yes| J[Switch to Backup]
        I -->|No| K[Graceful Degradation]
        
        J --> E
        K --> L[Limited Navigation Mode]
    end
```

## Configuration and Parameters

### Core EKF3 Parameters

#### Filter Enable and Selection

| Parameter | Default | Description |
|-----------|---------|-------------|
| `EK3_ENABLE` | 1 | Enable EKF3 (0=disabled, 1=enabled) |
| `EK3_IMU_MASK` | 1 | Bitmask of IMUs to use (1=first IMU, 3=first two IMUs) |
| `EK3_PRIMARY` | 0 | Primary core selection (0=auto, 1-3=manual core selection) |

#### GPS Integration Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `EK3_GPS_TYPE` | 0 | GPS selection (0=auto, 1=GPS1, 2=GPS2, 3=GPS3) |
| `EK3_VELNE_M_NSE` | 0.5 | GPS horizontal velocity measurement noise (m/s) |
| `EK3_VELD_M_NSE` | 0.7 | GPS vertical velocity measurement noise (m/s) |
| `EK3_POSNE_M_NSE` | 0.5 | GPS horizontal position measurement noise (m) |

#### Innovation Gate Settings

Innovation gates control measurement acceptance based on statistical consistency:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `EK3_VEL_I_GATE` | 500 | GPS velocity innovation gate (% of std deviation) |
| `EK3_POS_I_GATE` | 500 | GPS position innovation gate (% of std deviation) |
| `EK3_HGT_I_GATE` | 400 | Height innovation gate (% of std deviation) |
| `EK3_MAG_I_GATE` | 300 | Magnetometer innovation gate (% of std deviation) |
| `EK3_TAS_I_GATE` | 400 | True airspeed innovation gate (% of std deviation) |

#### Advanced Features Configuration

| Parameter | Default | Description |
|-----------|---------|-------------|
| `EK3_DRAG_BCOEF_X` | 0.0 | Ballistic coefficient for X-axis drag fusion (kg/m²) |
| `EK3_DRAG_BCOEF_Y` | 0.0 | Ballistic coefficient for Y-axis drag fusion (kg/m²) |
| `EK3_FLOW_USE` | 1 | Optical flow usage (0=disabled, 1=navigation, 2=terrain) |
| `EK3_RNG_USE_HGT` | 70 | Range finder use for height (% of max range) |

### Sensor-Specific Configuration

#### Optical Flow Parameters

For GPS-denied navigation and precision applications:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `EK3_FLOW_M_NSE` | 0.25 | Optical flow measurement noise (rad/s) |
| `EK3_FLOW_I_GATE` | 300 | Optical flow innovation gate (% of std deviation) |
| `EK3_FLOW_DELAY` | 10 | Optical flow measurement delay (ms) |
| `EK3_MAX_FLOW` | 2.5 | Maximum optical flow rate (rad/s) |

#### Magnetometer Configuration

For compass-based heading and magnetic anomaly detection:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `EK3_MAG_M_NSE` | 0.05 | Magnetometer measurement noise (Gauss) |
| `EK3_MAG_CAL` | 3 | In-flight magnetometer calibration (0=disabled, 1-5=modes) |
| `EK3_MAG_MASK` | 0 | Magnetometer fusion mask (bitmask of cores) |

### Performance Tuning Parameters

#### Process Noise Settings

These parameters control the rate of state estimation adaptation:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `EK3_GYRO_P_NSE` | 0.03 | Gyroscope process noise (rad/s) |
| `EK3_ACC_P_NSE` | 0.6 | Accelerometer process noise (m/s²) |
| `EK3_GBIAS_P_NSE` | 0.00001 | Gyroscope bias process noise (rad/s) |
| `EK3_ABIAS_P_NSE` | 0.005 | Accelerometer bias process noise (m/s²) |
| `EK3_WIND_P_NSE` | 0.1 | Wind velocity process noise (m/s²) |

#### Filter Convergence Settings

| Parameter | Default | Description |
|-----------|---------|-------------|
| `EK3_NOAID_M_NSE` | 10.0 | Non-aided horizontal position noise (m) |
| `EK3_YAW_M_NSE` | 0.5 | Yaw measurement noise (rad) |
| `EK3_BETA_MASK` | 0 | Sideslip fusion enable mask |

## Safety-Critical Features and Failsafe Mechanisms

EKF3 implements multiple layers of safety mechanisms to ensure reliable navigation under all operating conditions:

### Pre-Arm Safety Checks

Comprehensive validation before vehicle arming:

```mermaid
graph TB
    subgraph "EKF3 Pre-Arm Validation"
        A[Start Pre-Arm Check] --> B{IMU Health?}
        B -->|Fail| C[Report IMU Error]
        B -->|Pass| D{GPS Health?}
        
        D -->|Fail| E[Report GPS Error]
        D -->|Pass| F{Compass Health?}
        
        F -->|Fail| G[Report Compass Error]
        F -->|Pass| H{EKF Alignment?}
        
        H -->|Fail| I[Report Alignment Error]
        H -->|Pass| J{Innovation Gates?}
        
        J -->|Fail| K[Report Innovation Error]
        J -->|Pass| L[Pre-Arm PASS]
        
        C --> M[Arming Denied]
        E --> M
        G --> M
        I --> M
        K --> M
    end
```

### Innovation Monitoring and Fault Detection

Continuous sensor validation through statistical innovation analysis:

| Innovation Type | Threshold | Action |
|-----------------|-----------|--------|
| **GPS Velocity** | 5-sigma | Reject measurement, increase uncertainty |
| **GPS Position** | 5-sigma | Switch to backup GPS or dead reckoning |
| **Altitude** | 4-sigma | Switch to backup altimeter or GPS altitude |
| **Magnetometer** | 3-sigma | Switch to GPS heading or yaw-free mode |
| **Airspeed** | 4-sigma | Switch to synthetic airspeed or disable |

### Automatic Lane Switching

EKF3 maintains multiple independent filter cores and automatically switches to the healthiest:

```mermaid
stateDiagram-v2
    [*] --> Core0_Primary
    
    Core0_Primary --> Core1_Switch: Core 0 Unhealthy
    Core0_Primary --> Core2_Switch: Core 0 Failed
    
    Core1_Switch --> Core1_Primary: Switch Complete
    Core2_Switch --> Core2_Primary: Switch Complete
    
    Core1_Primary --> Core0_Recovery: Core 0 Recovered
    Core1_Primary --> Core2_Switch: Core 1 Failed
    
    Core2_Primary --> Core0_Recovery: Core 0 Recovered
    Core2_Primary --> Core1_Recovery: Core 1 Recovered
    
    Core0_Recovery --> Core0_Primary: Recovery Validated
    Core1_Recovery --> Core1_Primary: Recovery Validated
    
    note right of Core0_Primary
        Primary navigation core
        providing flight control
        with continuous health
        monitoring
    end note
    
    note right of Core1_Switch
        Automatic switching to
        backup core when primary
        becomes unhealthy
    end note
```

### Emergency Navigation Modes

Graceful degradation when multiple sensors fail:

| Failure Scenario | EKF3 Response | Navigation Capability |
|------------------|---------------|----------------------|
| **GPS Loss** | Switch to optical flow/dead reckoning | Limited position hold, return to launch |
| **Compass Failure** | GPS heading mode | Full navigation without magnetic heading |
| **Multiple GPS Loss** | Inertial navigation with optical flow | Short-term navigation, emergency landing |
| **Complete Position Loss** | Attitude-only mode | Stabilization only, manual recovery required |

## Performance Optimization

### Memory and Computational Requirements

EKF3 performance characteristics across different hardware platforms:

| Platform Type | RAM Usage | Flash Usage | CPU Load | Max Cores |
|---------------|-----------|-------------|----------|-----------|
| **STM32F4** | 32KB | 120KB | 15-25% | 1-2 |
| **STM32F7** | 48KB | 150KB | 10-20% | 2-3 |
| **STM32H7** | 64KB | 180KB | 8-15% | 3 |
| **Linux** | 256KB | N/A | 5-10% | 3 |

### Feature Selection for Resource-Constrained Platforms

Use compile-time feature flags to optimize for specific applications:

```cpp
// Enable GPS-denied navigation features
#define EK3_FEATURE_OPTFLOW_FUSION 1
#define EK3_FEATURE_BODY_ODOM 1

// Disable advanced features for basic platforms
#define EK3_FEATURE_DRAG_FUSION 0
#define EK3_FEATURE_EXTERNAL_NAV 0
```

### Performance Tuning Guidelines

#### Update Rate Optimization

| Component | Optimal Rate | Memory Impact | CPU Impact |
|-----------|--------------|---------------|------------|
| **IMU Processing** | 400-1000Hz | Low | Medium |
| **GPS Integration** | 10-25Hz | Medium | Low |
| **Optical Flow** | 20-50Hz | Medium | High |
| **Magnetometer** | 75Hz | Low | Low |

#### Innovation Gate Tuning

Conservative settings for high reliability:
```
EK3_VEL_I_GATE = 300  // Tighter velocity gates
EK3_POS_I_GATE = 300  // Tighter position gates
EK3_HGT_I_GATE = 300  // Tighter height gates
```

Aggressive settings for challenging environments:
```
EK3_VEL_I_GATE = 800  // Looser gates for poor GPS
EK3_POS_I_GATE = 800  // Accepts more GPS variation
EK3_HGT_I_GATE = 600  // Handles altitude variations
```

## Integration Examples and Usage Patterns

### Standard GPS Navigation Setup

Basic configuration for GPS-based autonomous navigation:

```cpp
// Enable EKF3 with single core
EK3_ENABLE = 1
EK3_IMU_MASK = 1
EK3_PRIMARY = 0

// GPS configuration for standard accuracy
EK3_GPS_TYPE = 0        // Auto GPS selection
EK3_VELNE_M_NSE = 0.5   // 0.5 m/s velocity noise
EK3_VELD_M_NSE = 0.7    // 0.7 m/s vertical velocity noise
EK3_POSNE_M_NSE = 0.5   // 0.5 m position noise

// Standard innovation gates
EK3_VEL_I_GATE = 500
EK3_POS_I_GATE = 500
EK3_HGT_I_GATE = 400
```

### Precision RTK Configuration

High-accuracy positioning setup for surveying and mapping:

```cpp
// Enable multiple cores for redundancy
EK3_ENABLE = 1
EK3_IMU_MASK = 3        // Use first two IMUs
EK3_PRIMARY = 0         // Auto core selection

// Tight GPS parameters for RTK
EK3_VELNE_M_NSE = 0.2   // 0.2 m/s for RTK velocity
EK3_VELD_M_NSE = 0.3    // 0.3 m/s vertical for RTK
EK3_POSNE_M_NSE = 0.1   // 0.1 m for RTK positioning

// Aggressive innovation gates for RTK precision
EK3_VEL_I_GATE = 300
EK3_POS_I_GATE = 300
EK3_HGT_I_GATE = 300
```

### Indoor GPS-Denied Navigation

Configuration for indoor flight with optical flow:

```cpp
// Enable optical flow features
EK3_FLOW_USE = 1        // Use flow for navigation
EK3_FLOW_M_NSE = 0.15   // 0.15 rad/s flow noise
EK3_FLOW_I_GATE = 300   // Conservative flow gates
EK3_MAX_FLOW = 2.5      // 2.5 rad/s maximum flow

// Range finder for altitude
EK3_RNG_USE_HGT = 70    // Use rangefinder up to 70%
EK3_RNG_USE_SPD = 2.0   // Switch to rangefinder at 2 m/s

// Relaxed GPS requirements for indoor transitions
EK3_GPS_CHECK = 31      // Skip some GPS checks indoors
```

### Multi-Sensor Redundant Configuration

High-reliability setup with sensor redundancy:

```cpp
// Maximum redundancy configuration
EK3_ENABLE = 1
EK3_IMU_MASK = 7        // Use all three IMUs
EK3_PRIMARY = 0         // Auto primary core selection

// Multiple sensor sources
EK3_SRC1_POSXY = 3      // GPS for position
EK3_SRC1_VELXY = 3      // GPS for velocity  
EK3_SRC1_POSZ = 1       // Barometer for altitude
EK3_SRC1_VELZ = 3       // GPS for vertical velocity
EK3_SRC1_YAW = 1        // Compass for heading

// Backup sensor configuration
EK3_SRC2_POSXY = 3      // Backup GPS
EK3_SRC2_VELXY = 3      // Backup GPS velocity
EK3_SRC2_POSZ = 1       // Backup barometer
EK3_SRC2_YAW = 1        // Backup compass
```

## Differences from EKF2 and Migration Guide

### Key Improvements in EKF3

| Feature | EKF2 | EKF3 | Benefits |
|---------|------|------|----------|
| **State Count** | 22 states | 24 states | Improved magnetic field modeling |
| **Multi-Core** | Single core | Up to 3 cores | Enhanced fault tolerance |
| **GPS Blending** | Limited | Advanced | Better GPS reliability |
| **Visual Odometry** | Basic | Advanced | Improved GPS-denied navigation |
| **Innovation Gates** | Fixed | Adaptive | Better sensor fault detection |
| **Lane Switching** | Manual | Automatic | Seamless redundancy |

### Migration Procedure from EKF2

#### Step 1: Parameter Conversion

Most EKF2 parameters map directly to EKF3 equivalents:

```cpp
// EKF2 to EKF3 parameter mapping
EK2_ENABLE      → EK3_ENABLE
EK2_GPS_TYPE    → EK3_GPS_TYPE  
EK2_VELNE_NOISE → EK3_VELNE_M_NSE
EK2_VELD_NOISE  → EK3_VELD_M_NSE
EK2_POSNE_NOISE → EK3_POSNE_M_NSE
```

#### Step 2: Feature Migration

| EKF2 Feature | EKF3 Equivalent | Migration Notes |
|--------------|-----------------|-----------------|
| `EK2_FLOW_ENABLE` | `EK3_FLOW_USE` | More granular flow control |
| `EK2_RNG_USE_HGT` | `EK3_RNG_USE_HGT` | Direct parameter mapping |
| `EK2_MAG_CAL` | `EK3_MAG_CAL` | Enhanced calibration modes |
| `EK2_GLITCH_RAD` | Automatic | EKF3 handles GPS glitches automatically |

#### Step 3: Validation and Testing

After migration, validate EKF3 performance:

1. **Ground Testing**: Verify pre-arm checks and sensor health
2. **Hover Testing**: Validate position hold and attitude control
3. **Navigation Testing**: Test waypoint navigation and RTL modes
4. **Failsafe Testing**: Verify sensor failover and recovery

#### Step 4: Advanced Feature Enablement

Enable EKF3-specific features after basic validation:

```cpp
// Enable advanced EKF3 features
EK3_DRAG_BCOEF_X = 0.08    // Enable drag estimation
EK3_BETA_MASK = 1          // Enable sideslip estimation
EK3_GSF_RUN_MASK = 1       // Enable GSF yaw estimator
```

### Known Differences and Considerations

#### Computational Requirements

EKF3 requires more processing power than EKF2:
- **CPU Usage**: 20-30% higher than EKF2
- **Memory Usage**: 40-50% higher RAM requirements
- **Startup Time**: Slightly longer initialization due to multi-core setup

#### Behavioral Changes

Key behavioral differences to expect:

| Aspect | EKF2 Behavior | EKF3 Behavior |
|--------|---------------|---------------|
| **GPS Glitch Handling** | Immediate rejection | Graduated response with innovation analysis |
| **Compass Failures** | Hard switching | Gradual weight reduction |
| **Altitude Sources** | Simple switching | Intelligent blending |
| **Lane Switching** | Manual operator intervention | Automatic based on health metrics |

## Troubleshooting and Diagnostics

### Common Configuration Issues

#### Pre-Arm Check Failures

| Error Message | Cause | Solution |
|---------------|-------|----------|
| "EKF3 IMU inconsistent" | IMU calibration or mounting | Recalibrate IMUs, check mounting |
| "EKF3 compass inconsistent" | Compass interference | Perform compass calibration, check wiring |
| "EKF3 GPS glitch" | Poor GPS reception | Wait for better GPS conditions |
| "EKF3 innovation high" | Sensor noise or failure | Check sensor connections, replace if needed |

#### Navigation Performance Issues

| Symptom | Probable Cause | Diagnostic Steps |
|---------|----------------|------------------|
| **Position Drift** | GPS multipath or poor HDOP | Check GPS status, move to open area |
| **Attitude Oscillation** | IMU vibration or noise | Check vibration isolation, filter settings |
| **Altitude Wandering** | Barometer interference | Check barometer location, static ports |
| **Heading Drift** | Magnetic interference | Compass calibration, check for interference |

### Log Analysis for Troubleshooting

#### Key Log Messages for Diagnostics

| Message | Purpose | Key Fields |
|---------|---------|------------|
| **XKF1** | Primary state estimates | Position, velocity, attitude, biases |
| **XKF3** | Innovation analysis | Velocity, position, magnetic innovations |
| **XKF4** | Filter health status | Variances, fault status, timeouts |
| **XKF5** | Optical flow diagnostics | Flow innovations, HAGL, range data |

#### Diagnostic Log Analysis Examples

**GPS Health Analysis:**
```python
# Check GPS innovation consistency
gps_innov = log_data.XKF3.IPN  # Position North innovation
gps_var = log_data.XKF4.SP     # Position variance

# Healthy GPS shows innovations < 100cm and variance < 5
healthy_gps = (abs(gps_innov) < 100) & (gps_var < 5.0)
```

**Compass Health Analysis:**
```python
# Check magnetic field consistency
mag_innov_x = log_data.XKF3.IMX  # Magnetic X innovation
mag_var = log_data.XKF4.SM       # Magnetic variance

# Healthy compass shows low innovations and stable variance
healthy_compass = (abs(mag_innov_x) < 50) & (mag_var < 2.0)
```

### Performance Tuning Based on Logs

#### Innovation Gate Optimization

Analyze innovation test ratios to optimize gates:

```python
# Calculate innovation test ratios
vel_test_ratio = log_data.XKF4.SV    # Velocity test ratio
pos_test_ratio = log_data.XKF4.SP    # Position test ratio

# Optimal gates show 95% acceptance (ratio < 1.0)
optimal_vel_gate = np.percentile(vel_test_ratio, 95) * current_gate
optimal_pos_gate = np.percentile(pos_test_ratio, 95) * current_gate
```

#### Core Selection Analysis

Monitor automatic lane switching effectiveness:

```python
# Track primary core changes
primary_core = log_data.XKF4.PI
core_switches = np.diff(primary_core) != 0

# Analyze core switch frequency and causes
switch_times = log_data.XKF4.TimeUS[core_switches]
error_scores_at_switch = log_data.XKF3.ErSc[core_switches]
```

### Advanced Diagnostic Techniques

#### Innovation Sequence Analysis

Detect systematic sensor issues through innovation patterns:

```python
# Detect systematic GPS bias
gps_innov_sequence = log_data.XKF3.IPN
systematic_bias = np.mean(gps_innov_sequence) > 50  # 50cm threshold

# Detect sensor intermittency
innovation_spikes = abs(np.diff(gps_innov_sequence)) > 200
intermittent_sensor = np.sum(innovation_spikes) > 10
```

#### Multi-Core Consistency Validation

Verify filter redundancy effectiveness:

```python
# Compare core estimates when multiple cores active
core_positions = {}
for core in range(3):
    core_data = log_data.XKF1[log_data.XKF1.C == core]
    core_positions[core] = np.sqrt(core_data.PN**2 + core_data.PE**2)

# Calculate inter-core agreement
pos_std = np.std([core_positions[i] for i in core_positions.keys()])
good_redundancy = pos_std < 1.0  # 1 meter agreement threshold
```

## Safety Considerations and Best Practices

### Critical Safety Requirements

EKF3 is a safety-critical navigation system requiring careful attention to configuration and monitoring:

#### Mandatory Pre-Flight Validations

1. **Filter Health Verification**
   - Ensure all pre-arm checks pass consistently
   - Verify innovation test ratios are within acceptable ranges
   - Confirm primary core selection is stable

2. **Sensor Redundancy Validation**
   - Test GPS failover between multiple receivers
   - Verify compass backup operation during interference
   - Validate barometer cross-checking capabilities

3. **Environmental Suitability Assessment**
   - Confirm GPS reception quality in operating environment
   - Assess magnetic interference sources near flight area
   - Validate optical flow surface texture for GPS-denied operations

#### Operational Safety Limits

| Parameter | Safe Range | Critical Threshold | Emergency Action |
|-----------|------------|-------------------|------------------|
| **Position Innovation** | < 2m | > 5m | Switch to backup GPS or RTL |
| **Velocity Innovation** | < 1 m/s | > 3 m/s | Reduce speed, verify sensors |
| **Attitude Error** | < 5° | > 15° | Stabilize mode, check IMU |
| **Core Switch Rate** | < 1/min | > 5/min | Land immediately, investigate |

### Risk Mitigation Strategies

#### Defense-in-Depth Architecture

```mermaid
graph TB
    subgraph "EKF3 Safety Architecture"
        A[Primary Navigation] --> B{Health Check}
        
        B -->|Healthy| C[Continue Mission]
        B -->|Degraded| D[Backup Systems]
        
        D --> E{Backup Available?}
        E -->|Yes| F[Switch to Backup]
        E -->|No| G[Safe Mode]
        
        F --> H[Monitor Recovery]
        G --> I[Emergency Landing]
        
        H --> J{Primary Recovered?}
        J -->|Yes| A
        J -->|No| G
    end
```

#### Graceful Degradation Modes

EKF3 implements multiple degradation levels based on available sensors:

1. **Full Navigation**: All sensors healthy, complete autonomous capability
2. **Limited GPS**: Single GPS source, reduced precision operations
3. **GPS-Denied**: Optical flow/inertial navigation, local operations only
4. **Attitude-Only**: IMU-based stabilization, manual control required
5. **Emergency**: Basic stabilization, immediate landing required

### Certification and Compliance Considerations

For commercial and safety-critical applications:

#### Documentation Requirements

- Complete system hazard analysis including EKF3 failure modes
- Sensor redundancy validation test procedures
- Emergency procedure documentation for all degradation modes
- Operator training materials for EKF3 health monitoring

#### Testing and Validation Standards

- Comprehensive pre-flight test procedures for all sensor systems
- Periodic sensor accuracy validation requirements
- Environmental testing across operational temperature and vibration ranges
- Software verification testing for all configuration parameters

## Conclusion

The AP_NavEKF3 Extended Kalman Filter represents the state-of-the-art in autonomous vehicle navigation, providing robust, multi-sensor fusion capabilities essential for safe and reliable autonomous operations. Its advanced 24-state architecture, multi-core redundancy, and comprehensive sensor integration make it suitable for the most demanding applications across all vehicle types.

Key strengths of EKF3 include:

- **Unmatched Reliability**: Multi-core architecture with automatic failover ensures continuous navigation
- **Comprehensive Sensor Support**: Integration of GPS, IMU, visual, and external navigation systems
- **Advanced Features**: Drag estimation, visual-inertial navigation, and precision landing capabilities
- **Safety-First Design**: Extensive health monitoring, innovation analysis, and graceful degradation
- **Proven Performance**: Deployed in over 1 million vehicles worldwide with continuous improvements

For successful EKF3 deployment, follow the configuration guidelines, implement proper sensor redundancy, and maintain rigorous pre-flight validation procedures. The investment in proper EKF3 setup and monitoring pays dividends in navigation reliability and operational safety.

---

*This documentation covers EKF3 version 3.0 and later. For the latest updates and advanced configuration options, refer to the ArduPilot documentation at https://ardupilot.org/dev/docs/extended-kalman-filter.html*

**Source Files:**
- `libraries/AP_NavEKF3/AP_NavEKF3.h` - Main EKF3 class interface
- `libraries/AP_NavEKF3/AP_NavEKF3_core.h` - Core filter implementation
- `libraries/AP_NavEKF3/AP_NavEKF3_feature.h` - Feature selection system
- `libraries/AP_NavEKF3/LogStructure.h` - Diagnostic logging structures

**Integration Points:**
- `libraries/AP_AHRS/` - Attitude and Heading Reference System
- `libraries/AP_GPS/` - GPS receiver integration
- `libraries/AP_Compass/` - Magnetometer sensor integration
- `libraries/AP_Baro/` - Barometric pressure sensors
- `libraries/AP_OpticalFlow/` - Optical flow sensor integration